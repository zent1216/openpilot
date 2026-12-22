"""롱컨 계획기 연결: 옆에서 들어오는 차가 있으면 실제 출력 가속이 줄고, 설정을 끄면 그대로 (MPC 계산기는 콤마에서만 빌드돼 가짜로 대체)."""
import importlib
import sys
import types
from types import SimpleNamespace as NS

import numpy as np
import pytest


@pytest.fixture
def planner_mod(monkeypatch):
  name = "openpilot.selfdrive.controls.lib.longitudinal_planner"
  mpc_name = "openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc"
  fake = types.ModuleType(mpc_name)

  class Mpc:
    def __init__(self, dt=0.05):
      self.source, self.crash_cnt, self.solve_time, self.t_follow_eff = "lead0", 0, 0.0, 0.6
      self.v_solution, self.a_solution, self.j_solution = 4.0 + fake.T_IDXS, np.full(13, 1.0), np.zeros(12)

    def __getattr__(self, k):
      return lambda *a, **kw: None

  import openpilot.cereal
  import openpilot.common  # noqa: F401
  fake.LongitudinalMpc = Mpc
  fake.LongitudinalPlanSource = NS(cruise="cruise", e2e="e2e", lead0="lead0")
  fake.T_IDXS = np.array([10.0 * (i / 12) ** 2 for i in range(13)])
  monkeypatch.setitem(sys.modules, mpc_name, fake)
  for m in ("openpilot.cereal.messaging", "openpilot.common.swaglog"):  # 콤마에서만 빌드되는 통신 부분
    if m not in sys.modules:
      stub = types.ModuleType(m)
      stub.cloudlog = NS(info=lambda *a: None)
      monkeypatch.setitem(sys.modules, m, stub)
      monkeypatch.setattr(sys.modules[m.rpartition(".")[0]], m.rpartition(".")[2], stub, raising=False)
  old = sys.modules.pop(name, None)
  mod = importlib.import_module(name)
  yield mod
  sys.modules.pop(name, None)
  if old is not None:
    sys.modules[name] = old


class SM(dict):
  logMonoTime = {"modelV2": 0}


def _sm(cut):
  xyz = NS(x=[0.0, 50.0], y=[0.0, 0.0], z=[0.0, 0.0], t=[0.0, 10.0])
  lead = NS(present=False, dRel=0.0, vLead=0.0, vRel=0.0)
  cs = NS(vEgo=4.0, aEgo=0.0, vCruise=50.0, standstill=False, steeringAngleDeg=0.0, gasPressed=False,
          junpilotCutInSpeed=cut[0], junpilotCutInDist=cut[1], junpilotCutInLat=cut[2])
  return SM(carState=cs, selfdriveState=NS(personality=0, junpilotGap=1, enabled=True, experimentalMode=True),
            carControl=NS(cruiseControl=NS(junpilotTargetSpeed=0.0), orientationNED=[0.0, 0.0, 0.0]), radarState=NS(leadOne=lead, leadTwo=lead),
            controlsState=NS(forceDecel=False, longControlState="pid"), vehicleParameters=NS(roll=0.0, angleOffsetDeg=0.0),
            modelV2=NS(action=NS(desiredAcceleration=0.8, shouldStop=False), position=xyz, velocity=xyz, acceleration=xyz,
                       orientationRate=xyz, leadsV3=[], meta=NS(disengagePredictions=NS(gasPressProbs=[1.0, 1.0]))))


@pytest.mark.parametrize("on", [True, False])
def test_planner_slows_for_near_cutin(planner_mod, monkeypatch, on):
  from openpilot.junpilot import store
  monkeypatch.setattr(store, "get_settings", lambda *a, **k: {"long_decel": 0, "cutin_slowdown": on})
  p = planner_mod.LongitudinalPlanner(NS(openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.3, steerRatio=16.0, wheelbase=3.0))
  for _ in range(60):
    p.update(_sm((0.0, 0.0, 0.0)))
  assert p.output_a_target > 0.0
  for _ in range(20):
    p.update(_sm((3.0, 2.0, -1.2)))
  assert (p.output_a_target < -0.5) == on
