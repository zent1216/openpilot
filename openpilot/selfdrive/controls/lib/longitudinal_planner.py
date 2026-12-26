#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.junpilot import long_safety
from openpilot.junpilot.cutin_near import NearCutIn
from openpilot.junpilot.stop_finish import StopFinish
from openpilot.junpilot.traffic import planned_stop

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.jp_decel = 1
    self.jp_decel_frame = 0
    self.jp_near_cutin = NearCutIn()
    self.jp_cutin_on = True
    self.jp_stop = StopFinish()
    self.jp_stop_on = True
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _jp_cluster_ratio(self) -> float:
    self._jp_cal_n = getattr(self, "_jp_cal_n", 0) - 1
    if self._jp_cal_n <= 0:
      self._jp_cal_n = 100
      try:
        from openpilot.junpilot.store import get_settings
        from openpilot.junpilot.speed import cluster_ratio
        self._jp_cal = cluster_ratio(get_settings())
      except Exception:
        self._jp_cal = 1.0
    return getattr(self, "_jp_cal", 1.0)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    # 준파일럿: 설정속도는 계기판 숫자 → 실제 속도로 (PV5 계기판은 실제보다 약 3~5% 높게 보임, 12/15)
    if self.CP.openpilotLongitudinalControl and v_cruise_kph < V_CRUISE_MAX:
      v_cruise /= self._jp_cluster_ratio()
    # 준파일럿 롱컨: 제한속도·과속카메라·구간단속·끼어들기 목표(controlsd 계산)를 크루즈 속도 상한으로.
    # 1.0은 속도를 모델이 정하고(신호·커브·흐름) 설정속도는 '넘지 않을 최대'라, 이 상한도 '넘지 않을 최대'로만 쓰임
    jp_target = float(getattr(sm['carControl'].cruiseControl, "junpilotTargetSpeed", 0.0))
    if jp_target > 0:
      v_cruise = min(v_cruise, jp_target / (self._jp_cluster_ratio() if self.CP.openpilotLongitudinalControl else 1.0))
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.jp_decel_frame % 100 == 0:  # 1초마다 설정 읽기
      try:
        from openpilot.junpilot import store
        self.jp_decel = int(store.get_settings().get("long_decel", 0))
        self.jp_cutin_on = bool(store.get_settings().get("cutin_slowdown", True))
        self.jp_stop_on = bool(store.get_settings().get("stop_finish", True))
      except Exception:
        self.jp_decel = 1
      try:
        self.mpc.jp_night = long_safety.is_night()
      except Exception:
        self.mpc.jp_night = False
    self.jp_decel_frame += 1
    jp_gap = int(getattr(sm['selfdriveState'], "junpilotGap", 0))
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, jp_gap=jp_gap, jp_decel=self.jp_decel)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, jp_gap=jp_gap, jp_decel=self.jp_decel)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    # 준파일럿: 앞차보다 빠르거나 비슷한데 이미 가까우면 더 가속하지 않음 (감속은 그대로)
    if self.CP.openpilotLongitudinalControl and jp_gap:
      lead = sm['radarState'].leadOne
      output_a_target = long_safety.cap_accel_toward_lead(float(output_a_target), v_ego, bool(lead.present), float(lead.dRel),
                                                          float(lead.vLead), self.mpc.t_follow_eff)
      # 가까운 앞차가 갑자기 사라지면 1.5초는 가속하지 않음 (순정 카메라가 아직 그 차를 보고 세게 제동하는 경우)
      if not hasattr(self, "jp_lead_loss"):
        self.jp_lead_loss = long_safety.LeadLossHold()
      cap = self.jp_lead_loss.update(DT_MDL, bool(lead.present), float(lead.dRel))
      if cap is not None:
        output_a_target = min(output_a_target, cap)
      # 바로 옆(8m 안)에서 우리 차로로 들어오는 차: 부드럽게 감속 (12/22 10:24 SUV)
      cs = sm['carState']
      cap = self.jp_near_cutin.update(self.dt, v_ego, float(getattr(cs, "junpilotCutInSpeed", 0.0)),
                                      float(getattr(cs, "junpilotCutInDist", 0.0)), float(getattr(cs, "junpilotCutInLat", 0.0)),
                                      self.jp_cutin_on and not reset_state)
      if cap is not None:
        output_a_target = min(output_a_target, cap)
    # 앞차 없이 정지선에 설 때 끝까지 줄여 기어가지 않게 (12/27 01:49). 더 줄이는 쪽으로만
    if self.CP.openpilotLongitudinalControl:
      try:
        lead, md = sm['radarState'].leadOne, sm['modelV2']
        output_a_target = self.jp_stop.update(self.dt, v_ego, float(output_a_target), float(md.action.desiredAcceleration),
                                              planned_stop(list(md.velocity.x), list(md.position.x)), bool(lead.present),
                                              float(lead.dRel), self.jp_stop_on and not reset_state)
      except Exception:  # 보조 기능이라 입력이 이상하면 원래 목표를 그대로 씀
        self.jp_stop.reset()
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
