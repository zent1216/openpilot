#!/usr/bin/env python3
import math
import os
import time
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS, LAT_SMOOTH_SECONDS_ANGLE
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'radarState'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    # 준파일럿: 순정 크루즈(PCM) 차량에서 설정속도 자동 조절
    from openpilot.junpilot.gap import AutoGap
    from openpilot.junpilot.speed import SpeedPlanner
    # 롱컨에서도 만든다: 커브·단속 감속 목표를 롱컨 크루즈 상한으로 씀 (예전엔 롱컨이면 안 만들어서 단속 감속이 빠졌음)
    self.jp_speed = SpeedPlanner()
    self.jp_gap = AutoGap()
    self.jp_telemetry = None
    try:
      from openpilot.junpilot.ai_record import Sender
      self.jp_telemetry = Sender()
    except Exception:
      cloudlog.warning("junpilot steering telemetry unavailable")
    self._jp_steer = (1.0, 0.0, 0)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def jp_curve_learn(self):
    """커브 자가 학습 (설정에서 끄면 None). 설정·초기화 요청은 1초에 한 번만 확인."""
    self._jp_learn_n = getattr(self, "_jp_learn_n", 0) - 1
    if self._jp_learn_n <= 0:
      self._jp_learn_n = 100
      try:
        from openpilot.junpilot.store import get_settings
        self._jp_learn_on = bool(get_settings().get("curve_learn", True))
        if self._jp_learn_on and not hasattr(self, "_jp_learner"):
          from openpilot.junpilot.curve_learn import CurveLearner
          self._jp_learner = CurveLearner()
        if self._jp_learn_on and os.path.exists(self._jp_learner.path + ".reset"):  # 관리 화면에서 초기화 요청
          os.remove(self._jp_learner.path + ".reset")
          self._jp_learner.reset()
      except Exception:
        self._jp_learn_on = False
    return self._jp_learner if self._jp_learn_on else None

  def jp_lines(self, CS, model_v2):
    """가운데 맞추기들이 볼 차선 (왼쪽 y들, 오른쪽 y들, 왼쪽·오른쪽 확신도, 대신 썼는지).
    가드레일·연석을 차선으로 착각한 줄은 반대쪽 줄과 기억한 폭으로 바꾼다 (12/29). 문제가 생기면 모델 차선 그대로."""
    lines, probs = model_v2.laneLines, model_v2.laneLineProbs
    raw = (list(lines[1].y), list(lines[2].y), float(probs[1]), float(probs[2]))
    try:
      if not hasattr(self, "_jp_lg"):
        from openpilot.junpilot.line_guard import LineGuard
        self._jp_lg = LineGuard()
      # 모델이 새로 나올 때 한 번만 (20Hz). 가운데 맞추기 세 곳이 한 주기에 각각 부르므로 프레임 번호로 거른다
      if model_v2.frameId != getattr(self, "_jp_lg_frame", None):
        self._jp_lg_frame = model_v2.frameId
        stds = model_v2.laneLineStds
        changing = CS.leftBlinker or CS.rightBlinker or model_v2.meta.laneChangeState != LaneChangeState.off
        self._jp_lg.update(DT_CTRL * 5, CS.vEgo, raw[0][0], raw[1][0], raw[2], raw[3], float(stds[1]), float(stds[2]), bool(changing))
      return (*self._jp_lg.fix(*raw), self._jp_lg.side != 0)
    except Exception:
      return (*raw, False)

  def jp_close_lead_center(self, CS, model_v2, model_curv: float) -> float:
    """근접 앞차 차로 중앙 유지 보정 곡률 (설정에서 끄면 0). 입력이 이상하면 0. 모듈 안 부호는 음수 = 오른쪽."""
    self._jp_center_n = getattr(self, "_jp_center_n", 0) - 1
    if self._jp_center_n <= 0:
      self._jp_center_n = 100
      try:
        from openpilot.junpilot.store import get_settings
        self._jp_center_on = bool(get_settings().get("close_lead_center", True))
      except Exception:
        self._jp_center_on = False
    if not getattr(self, "_jp_center_on", False):
      if hasattr(self, "_jp_center"):
        self._jp_center.reset()
      return 0.0
    try:
      if not hasattr(self, "_jp_center"):
        from openpilot.junpilot.close_lead_center import CloseLeadCentering
        self._jp_center = CloseLeadCentering()
      lines, probs = model_v2.laneLines, model_v2.laneLineProbs
      if len(lines) < 3 or len(probs) < 3 or len(lines[1].y) == 0 or len(lines[2].y) == 0:
        self._jp_center.reset()
        return 0.0
      ly, ry, lp, rp, _ = self.jp_lines(CS, model_v2)
      lead = self.sm['radarState'].leadOne if self.sm.valid['radarState'] else None
      # 핸들 토크 + = 왼쪽 (PV5 로그로 확인)
      blocked = bool((CS.steeringPressed and CS.steeringTorque > 0) or CS.leftBlinker or CS.rightBlinker or
                     model_v2.meta.laneChangeState != LaneChangeState.off)
      return self._jp_center.update(DT_CTRL, CS.vEgo, bool(lead is not None and lead.present),
                                    float(lead.dRel) if lead is not None else 0.0,
                                    float(ly[0]), float(ry[0]), lp, rp, blocked, model_curv,
                                    bool(CS.steeringPressed and CS.steeringTorque < 0))
    except Exception:
      return 0.0

  def _jp_route(self) -> str:
    v = self.params.get("CurrentRoute")
    return v.decode() if isinstance(v, bytes) else (v or "")

  def jp_shadow(self, CS, CC, model_v2):
    """쉐도잉 기록: 모델이 하려던 것 vs 내가 한 조작을 0.1초마다 한 줄 (설정에서 끄면 멈춤). 오류가 나도 주행엔 영향 없음."""
    try:
      self._jp_sh_n = getattr(self, "_jp_sh_n", 0) - 1
      if self._jp_sh_n <= 0:
        self._jp_sh_n = 100
        from openpilot.junpilot.store import get_settings
        self._jp_sh_on = bool(get_settings().get("shadow_log", True))
        if self._jp_sh_on and not hasattr(self, "_jp_sh"):
          from openpilot.junpilot.shadow_log import ShadowLog
          self._jp_sh = ShadowLog(self._jp_route)
      if not getattr(self, "_jp_sh_on", False) or CS.vEgo < 0.5:
        return
      from openpilot.junpilot.cruise_learn import max_curvature
      lead = self.sm['radarState'].leadOne if self.sm.valid['radarState'] else None
      present = bool(lead is not None and lead.present)
      lines = model_v2.laneLines
      # 위치: 제어 루프에 영향이 없도록 따로 구독하고, 1초에 한 번만 읽음
      if not hasattr(self, "_jp_gps_sm"):
        self._jp_gps_sm = messaging.SubMaster(['gpsLocationExternal'])
        self._jp_gps = (0.0, 0.0, 0.0)
        self._jp_gps_t = 0.0
      if time.monotonic() - self._jp_gps_t >= 1.0:
        self._jp_gps_t = time.monotonic()
        self._jp_gps_sm.update(0)
        g = self._jp_gps_sm['gpsLocationExternal']
        self._jp_gps = (float(g.latitude), float(g.longitude), float(g.bearingDeg)) if self._jp_gps_sm.valid['gpsLocationExternal'] and g.hasFix else (0.0, 0.0, 0.0)
      self._jp_sh.update(time.monotonic(), {
        "v": float(CS.vEgo), "a": float(CS.aEgo), "steer_deg": float(CS.steeringAngleDeg), "curv": float(self.curvature),
        "curv_model": float(model_v2.action.desiredCurvature), "a_model": float(model_v2.action.desiredAcceleration),
        "k_ahead": max_curvature(list(model_v2.velocity.x), list(model_v2.orientationRate.z)),
        "drv_tq": float(CS.steeringTorque), "brake": int(CS.brakePressed), "gas": int(CS.gasPressed),
        "blinker": int(CS.leftBlinker) + 2 * int(CS.rightBlinker), "lat": int(CC.latActive), "long": int(CC.longActive),
        "cruise": int(CS.cruiseState.enabled), "set_kph": float(CS.cruiseState.speed) * 3.6,
        "lead": int(present), "d_rel": float(lead.dRel) if present else 0.0, "v_rel": float(lead.vRel) if present else 0.0,
        "lane_l": float(lines[1].y[0]) if len(lines) > 2 and len(lines[1].y) else 0.0,
        "lane_r": float(lines[2].y[0]) if len(lines) > 2 and len(lines[2].y) else 0.0,
        "steer_pressed": int(CS.steeringPressed), "gap": int(getattr(CS, "junpilotCruiseGap", 0) or 0),
        "lat_deg": self._jp_gps[0], "lon_deg": self._jp_gps[1], "bearing": self._jp_gps[2]})
    except Exception:
      pass

  def jp_drive_style(self, CS, CC):
    """내 운전 학습: 크루즈를 안 쓰고 직접 속도를 정할 때만 습관을 모은다. 오류가 나도 주행엔 영향 없음."""
    try:
      self._jp_style_n = getattr(self, "_jp_style_n", 0) - 1
      if self._jp_style_n <= 0:
        self._jp_style_n = 100
        from openpilot.junpilot.store import get_settings
        self._jp_style_on = bool(get_settings().get("style_learn", True))
        if self._jp_style_on and not hasattr(self, "_jp_style"):
          from openpilot.junpilot.drive_style import DriveStyle
          self._jp_style = DriveStyle()
        if hasattr(self, "_jp_style") and os.path.exists(self._jp_style.path + ".reset"):
          os.remove(self._jp_style.path + ".reset")
          self._jp_style.reset()
      if not getattr(self, "_jp_style_on", False):
        return
      lead = self.sm['radarState'].leadOne if self.sm.valid['radarState'] else None
      present = bool(lead is not None and lead.present)
      # 롱컨(크루즈)을 쓰는 동안은 내 습관이 아니므로 배우지 않음
      manual = not (CC.longActive or CS.cruiseState.enabled)
      now = time.monotonic()
      self._jp_style.update(now, CS.vEgo, CS.aEgo, 0.0, manual, bool(CS.brakePressed),
                            bool(CS.leftBlinker or CS.rightBlinker), bool(CS.standstill), present,
                            float(lead.dRel) if present else 0.0, float(lead.vRel) if present else 0.0,
                            curvature=float(self.curvature))
      self._jp_style.maybe_save(now)
      self._jp_style.maybe_apply(now, CS.vEgo)
    except Exception:
      pass

  def jp_lane_center(self, CS, model_v2, model_curv: float, hold: bool) -> float:
    """차로 가운데 맞추기 보정 곡률 (설정에서 끄면 0). 입력이 이상하면 0."""
    try:
      self._jp_lane_n = getattr(self, "_jp_lane_n", 0) - 1
      if self._jp_lane_n <= 0:
        self._jp_lane_n = 100
        from openpilot.junpilot.store import get_settings
        s = get_settings()
        self._jp_lane_on = bool(s.get("lane_center", True))
        self._jp_lane_off = int(s.get("lane_offset", 0)) / 100.0
        if not hasattr(self, "_jp_lane"):
          from openpilot.junpilot.lane_center import LaneCenter
          self._jp_lane = LaneCenter()
          self._jp_lane_save = 0
        self._jp_lane_save += 1
        if self._jp_lane_save >= 60:  # 1분마다 최근 주행 상태를 관리 화면용으로 저장
          self._jp_lane_save = 0
          st = self._jp_lane.stats()
          if st is not None:
            from openpilot.junpilot import store
            store.save("lane_center.json", dict(st, on=self._jp_lane_on, offset_cm=round(self._jp_lane_off * 100)))
      lines, probs = model_v2.laneLines, model_v2.laneLineProbs
      if len(lines) < 3 or len(probs) < 3 or len(lines[1].y) == 0 or len(lines[2].y) == 0:
        return 0.0
      lys, rys, lp, rp, _ = self.jp_lines(CS, model_v2)
      ly, ry = float(lys[0]), float(rys[0])
      if not (math.isfinite(ly) and math.isfinite(ry) and math.isfinite(model_curv)):
        return 0.0
      lane_change = model_v2.meta.laneChangeState != LaneChangeState.off
      return self._jp_lane.update(DT_CTRL, CS.vEgo, True, self._jp_lane_on, self._jp_lane_off, ly, ry,
                                  lp, rp, model_curv, bool(CS.leftBlinker or CS.rightBlinker),
                                  lane_change, bool(CS.steeringPressed or hold))
    except Exception:
      return 0.0

  def jp_lane_learn(self, CS, model_v2, model_curv: float, lat_active: bool) -> float:
    """차로 가운데 학습 보정 곡률 (설정에서 끄면 0). 입력이 이상하면 0."""
    try:
      self._jp_ll_n = getattr(self, "_jp_ll_n", 0) - 1
      if self._jp_ll_n <= 0:
        self._jp_ll_n = 100
        from openpilot.junpilot import store
        # 12/25: '오파 1.0 조향 우선'과 따로 동작. 같이 꺼져 있어서 12/18부터 가운데 학습이 한 번도 안 돌았음
        self._jp_ll_on = bool(store.get_settings().get("center_learn", True))
        if not hasattr(self, "_jp_ll"):
          from openpilot.junpilot.lane_learn import LaneLearn
          self._jp_ll = LaneLearn(store.load("lane_learn.json", None))
          self._jp_ll_save = 0
        path = store._path("lane_learn.json.reset")
        if os.path.exists(path):  # 관리 화면에서 초기화 요청
          os.remove(path)
          self._jp_ll.reset_bins()
        self._jp_ll_save += 1
        if self._jp_ll_save >= 60 and self._jp_ll.dirty:  # 1분마다 배운 값 저장 (다음 주행에도 씀)
          self._jp_ll_save = 0
          self._jp_ll.dirty = False
          store.save("lane_learn.json", self._jp_ll.to_dict())
      ll = getattr(self, "_jp_ll", None)
      if ll is None:
        return 0.0
      lines, probs = model_v2.laneLines, model_v2.laneLineProbs
      if len(lines) < 3 or len(probs) < 3 or len(lines[1].y) == 0 or len(lines[2].y) == 0 or not math.isfinite(model_curv):
        return ll.update(DT_CTRL, CS.vEgo, False, self._jp_ll_on, 0.0, [], [], [], [], 0.0, 0.0, False, False, False)
      lane_change = model_v2.meta.laneChangeState != LaneChangeState.off
      ly, ry, lp, rp, guessed = self.jp_lines(CS, model_v2)
      return ll.update(DT_CTRL, CS.vEgo, lat_active, self._jp_ll_on, model_curv,
                       list(lines[1].x), ly, list(lines[2].x), ry, lp, rp,
                       bool(CS.leftBlinker or CS.rightBlinker), lane_change,
                       bool(CS.steeringPressed), learn=not guessed)
    except Exception:
      return 0.0

  def jp_inner_guard(self, CS, model_v2, model_curv: float, lat_active: bool) -> float:
    """커브 안쪽 선 지키기 보정 곡률 (기본 꺼짐, 끄면 0). '오파 1.0 조향 우선'과 따로 켠다. 입력이 이상하면 0."""
    try:
      self._jp_ig_n = getattr(self, "_jp_ig_n", 0) - 1
      if self._jp_ig_n <= 0:
        self._jp_ig_n = 100
        from openpilot.junpilot.store import get_settings
        self._jp_ig_on = bool(get_settings().get("inner_guard", False))
        if not hasattr(self, "_jp_ig"):
          from openpilot.junpilot.inner_guard import InnerGuard
          self._jp_ig = InnerGuard()
      if not (self._jp_ig_on and lat_active):
        self._jp_ig.reset()
        self._jp_ig_k = 0.0
      elif self.sm.updated['modelV2']:   # 모델이 새로 나올 때만 (20Hz)
        lines, probs, stds, edges = model_v2.laneLines, model_v2.laneLineProbs, model_v2.laneLineStds, model_v2.roadEdges
        if len(lines) < 3 or len(probs) < 3 or len(stds) < 3 or len(edges) < 2:
          self._jp_ig.reset()
          self._jp_ig_k = 0.0
        else:
          blocked = (CS.leftBlinker or CS.rightBlinker or CS.steeringPressed or
                     model_v2.meta.laneChangeState != LaneChangeState.off)
          self._jp_ig_k = self._jp_ig.update(DT_CTRL * 5, CS.vEgo, True, True, bool(blocked), model_curv,
                                             list(lines[1].x), list(lines[1].y), list(lines[2].y),
                                             float(probs[1]), float(probs[2]), float(stds[1]), float(stds[2]),
                                             float(edges[0].y[0]), float(edges[1].y[0]))
      k = getattr(self, "_jp_ig_k", 0.0)
      # 모델이 커브를 풀면 보정도 바로 따라 줄어듦 (0.05초 전 값으로 과하게 밀지 않게)
      return k if math.isfinite(k) and k * model_curv < 0.0 and abs(k) <= 0.3 * abs(model_curv) else 0.0
    except Exception:
      return 0.0

  def jp_inner_learn(self, CS, model_v2, lat_active: bool):
    """커브 안쪽 여유 스스로 배우기: 커브마다 나/오파의 여유를 재서 '커브 안쪽 선 지키기' 목표값을 맞춘다. 오류가 나도 주행엔 영향 없음."""
    try:
      self._jp_il_n = getattr(self, "_jp_il_n", 0) - 1
      if self._jp_il_n <= 0:
        self._jp_il_n = 100
        from openpilot.junpilot import inner_learn, store
        self._jp_il_on = bool(store.get_settings().get("style_learn", True))
        if not hasattr(self, "_jp_il"):
          self._jp_il = inner_learn.InnerLearn(inner_learn.saved())
          self._jp_il_save = 0
        path = store._path(inner_learn.FILE + ".reset")
        if os.path.exists(path):  # 앱에서 초기화 요청
          os.remove(path)
          self._jp_il.reset()
        self._jp_il_save += 1
        if self._jp_il.dirty and (self._jp_il_save >= 30 or CS.vEgo < 0.1):
          self._jp_il_save = 0
          self._jp_il.dirty = False
          store.save(inner_learn.FILE, self._jp_il.to_dict())
      guard = getattr(self, "_jp_ig", None)
      if not self._jp_il_on:
        if guard is not None:
          from openpilot.junpilot.inner_guard import MARGIN
          guard.margin = MARGIN
        return
      if guard is not None and guard.acc == 0.0:  # 보정 중에는 목표를 바꾸지 않음
        guard.margin = self._jp_il.margin
      if not self.sm.updated['modelV2']:
        return
      lines, probs, stds, edges = model_v2.laneLines, model_v2.laneLineProbs, model_v2.laneLineStds, model_v2.roadEdges
      if len(lines) < 3 or len(probs) < 3 or len(stds) < 3 or len(edges) < 2:
        return
      turning = CS.leftBlinker or CS.rightBlinker or model_v2.meta.laneChangeState != LaneChangeState.off
      self._jp_il.observe(DT_CTRL * 5, CS.vEgo, float(self.curvature), float(lines[1].y[0]), float(lines[2].y[0]),
                          float(probs[1]), float(probs[2]), float(stds[1]), float(stds[2]),
                          float(edges[0].y[0]), float(edges[1].y[0]), lat_active, bool(CS.steeringPressed), bool(turning),
                          bool(getattr(self, "_jp_ig_on", False)))
    except Exception:
      pass

  def jp_steer_stock(self) -> bool:
    """순정 조향(준파일럿 조향 보정 모두 끔). 1초에 한 번만 설정을 읽고, 못 읽으면 순정으로 둔다."""
    self._jp_stock_n = getattr(self, "_jp_stock_n", 0) - 1
    if self._jp_stock_n <= 0:
      self._jp_stock_n = 100
      try:
        from openpilot.junpilot.store import get_settings
        from openpilot.junpilot import op_first
        st = get_settings()
        # '오파 1.0 조향 우선'이 켜져 있으면 예전 조향 보정 설정과 상관없이 순정 조향
        self._jp_stock = bool(st.get("steer_stock", True)) or op_first.enabled(st)
      except Exception:
        self._jp_stock = True
    return getattr(self, "_jp_stock", True)

  def jp_steer_scale(self) -> float:
    from openpilot.junpilot.store import steer_tuning
    scale, off, n = self._jp_steer
    if n <= 0:  # 1초에 한 번만 파일을 읽음
      scale, off = steer_tuning()
      n = 100
    self._jp_steer = (scale, off, n - 1)
    return scale

  def jp_driver_monitoring_enabled(self) -> bool:
    """PV5에서 오픈파일럿 DM 강제감속을 적용할지 1초마다 확인."""
    self._jp_dm_n = getattr(self, "_jp_dm_n", 0) - 1
    if self._jp_dm_n <= 0:
      self._jp_dm_n = 100
      try:
        from openpilot.junpilot.store import get_settings
        self._jp_dm_enabled = bool(get_settings().get("op_dm_alerts", False))
      except Exception:
        self._jp_dm_enabled = True
    return self.CP.carFingerprint != "KIA_PV5" or getattr(self, "_jp_dm_enabled", True)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):  # 1.0: 토크 조향일 때만 (PV5 각도 조향은 해당 없음)
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    self.jp_before = new_desired_curvature
    # 준파일럿: 앱에서 정한 커브 조향 양 × 커브 자가 학습 배율 (각도 조향 차)
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      model_curv = new_desired_curvature
      # 앞차 근접 차로 중앙 유지 (12/24): 정체에서 모델이 왼쪽으로 붙는 버릇. 예전 조향 보정·'조향 우선'과 상관없이 동작
      if CC.latActive:
        close_corr = -self.jp_close_lead_center(CS, model_v2, model_curv)
      else:
        close_corr = 0.0
        if hasattr(self, "_jp_center"):
          self._jp_center.reset()
      learn = self.jp_curve_learn()
      if learn is not None:
        learn.update(time.monotonic(), CS.vEgo, model_curv, self.curvature, CC.latActive, CS.steeringPressed,
                     CS.leftBlinker or CS.rightBlinker)
      stock = self.jp_steer_stock()
      if CC.latActive and stock:
        # 순정 조향: 모델 곡률을 그대로 씀 (커브 배율·미리 꺾기·차로 가운데 보정 모두 끔)
        if hasattr(self, "_jp_lane"):
          self._jp_lane.reset()
      elif CC.latActive:
        new_desired_curvature *= self.jp_steer_scale() * (learn.scale(model_curv, CS.vEgo) if learn is not None else 1.0)
        # 배운 타이밍만큼 모델 경로를 미리 따라간다(커브 진입·탈출을 운전자처럼 조금 일찍). 최대 0.3초.
        tau = learn.lead_seconds() if learn is not None else 0.0
        if tau > 0.0:
          from openpilot.junpilot.curve_learn import curvature_ahead
          from openpilot.selfdrive.modeld.constants import ModelConstants
          vx, yr = list(model_v2.velocity.x), list(model_v2.orientationRate.z)
          new_desired_curvature += (curvature_ahead(vx, yr, ModelConstants.T_IDXS, tau) -
                                    curvature_ahead(vx, yr, ModelConstants.T_IDXS, 0.0))
        # 12/15: 이 모듈과 앞차 근접 보정은 안에서 '+ = 왼쪽'으로 계산한다. 오파 곡률은 '+ = 오른쪽'이라 부호를 바꿔 더한다
        # (예전엔 그대로 더해서 반대쪽으로 밀었음)
        # 차로 가운데 맞추기 + 차로 위치 보정(cm): 한쪽으로 붙어 가는 버릇을 몇 초 평균으로 천천히 되돌림
        new_desired_curvature -= self.jp_lane_center(CS, model_v2, model_curv, abs(close_corr) > 1e-6)
      else:
        if hasattr(self, "_jp_lane"):
          self._jp_lane.reset()
      new_desired_curvature += close_corr
      # 차로 가운데 학습 (12/15): 상황별로 가운데에서 벗어나는 만큼 배워서 되돌림. 순정 조향과 상관없이 동작
      new_desired_curvature += self.jp_lane_learn(CS, model_v2, model_curv, bool(CC.latActive))
      # 커브 안쪽 선 지키기 (12/22, 기본 꺼짐): 안쪽 선에 너무 가까우면 조금 덜 꺾음. 바깥쪽으로만, 크기 제한 있음
      new_desired_curvature += self.jp_inner_guard(CS, model_v2, model_curv, bool(CC.latActive))
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    if not hasattr(self, "_jp_op1_smooth"):  # modeld와 같은 값을 써야 하므로 시동 때 한 번만 정함
      from openpilot.junpilot import op_first
      self._jp_op1_smooth = op_first.enabled()
    from openpilot.junpilot.op_first import lat_smooth_seconds
    lat_smooth = lat_smooth_seconds(self.CP.steerControlType == car.CarParams.SteerControlType.angle,
                                    LAT_SMOOTH_SECONDS_ANGLE, LAT_SMOOTH_SECONDS, self._jp_op1_smooth)
    lat_delay = self.sm["lateralDelay"].lateralDelay + lat_smooth

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop
    if self.jp_speed is not None:
      self.jp_speed.has_lead = bool(self.sm['longitudinalPlan'].hasLead)
      self.jp_speed.lead = self.sm['radarState'].leadOne if self.sm.valid['radarState'] else None
      self.jp_speed.op_long = bool(self.CP.openpilotLongitudinalControl)
      self.jp_speed.op_enabled = bool(CC.enabled)
      jp_target = self.jp_speed.update(CS, self.sm['modelV2'])  # 운전자 설정속도 기억을 위해 항상 호출
      CC.cruiseControl.junpilotTargetSpeed = float(jp_target) if CC.enabled else 0.0
      CC.cruiseControl.junpilotTargetReason = int(self.jp_speed.reason) if (CC.enabled and jp_target > 0) else 0
      CC.cruiseControl.junpilotTurnYieldSpeed = float(self.jp_speed.settings.get("turn_yield_kph", 30)) / 3.6
      CC.cruiseControl.junpilotBigTurnTest = bool(self.jp_speed.settings.get("big_turn_test", False))
      CC.cruiseControl.junpilotQuickYield = bool(self.jp_speed.settings.get("quick_yield", False))
      from openpilot.junpilot import cluster_test
      CC.cruiseControl.junpilotClusterTest = cluster_test.current_step(CS.vEgo)
      base_gap = int(self.jp_speed.settings.get("follow_gap", 0))  # 0이면 차간거리 건드리지 않음
      has_lead = self.sm['longitudinalPlan'].hasLead
      learn = self.jp_speed.learner
      learned_gap = learn.gap_for(CS.vEgo, has_lead) if learn is not None else None
      if base_gap == 0:
        # '그대로 두기': 자동 단계 조절은 하지 않고, 운전자가 그 상황에서 직접 골랐던 단계(학습)만 맞춤
        CC.cruiseControl.junpilotGap = learned_gap or 0
      elif self.jp_speed.settings.get("auto_gap", True):
        CC.cruiseControl.junpilotGap = self.jp_gap.update(time.monotonic(), CS.vEgo, has_lead, base_gap,
                                                          CC.enabled and CS.cruiseState.enabled, learned_gap)
      else:
        CC.cruiseControl.junpilotGap = base_gap
      if self.CP.openpilotLongitudinalControl and self.sm['selfdriveState'].junpilotGap:
        # 롱컨: 오파 단계(selfdrived, 시작 단계 유지)에 카메라(순정) 단계를 버튼으로 맞춤
        CC.cruiseControl.junpilotGap = int(self.sm['selfdriveState'].junpilotGap)

    self.jp_drive_style(CS, CC)
    self.jp_inner_learn(CS, self.sm['modelV2'], bool(CC.latActive))
    self.jp_shadow(CS, CC, self.sm['modelV2'])

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    if self.sm['selfdriveState'].junpilotGap:
      hudControl.leadDistanceBars = self.sm['selfdriveState'].junpilotGap  # 준파일럿: 계기판 막대 1~4칸
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((self.jp_driver_monitoring_enabled() and self.sm['driverMonitoringState'].noResponseForceDecel) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)
    if self.jp_telemetry is not None:
      try:
        self.jp_telemetry.steering(self.sm, self.VM, CC, self.jp_before, self.CP.steerControlType == car.CarParams.SteerControlType.angle)
      except Exception:
        pass

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
