from openpilot.junpilot.close_lead_center import CloseLeadCentering, MAX_CORRECTION, lane_offset

V = 15 / 3.6


def _run(c, n=100, **kw):
  args = {"v_ego": V, "lead_present": True, "d_rel": 5.0, "left_y": -0.9, "right_y": 1.8, "left_prob": 0.95, "right_prob": 0.9,
          "blocked": False}
  args.update(kw)
  out = 0.0
  for _ in range(n):
    out = c.update(0.05, **args)
  return out


def test_offset_sign():
  assert lane_offset(-0.9, 1.8) < 0  # 왼쪽으로 치우침
  assert lane_offset(-1.6, 1.2) > 0


def test_pulls_right_when_close_and_left():
  # 어젯밤 87분: 앞차 5m, 왼쪽 0.45m → 오른쪽(음수)으로 보정
  out = _run(CloseLeadCentering())
  assert -MAX_CORRECTION <= out < -0.001


def test_never_pushes_left():
  assert _run(CloseLeadCentering(), left_y=-1.8, right_y=0.9) == 0.0


def test_deadband_center_ok():
  assert _run(CloseLeadCentering(), left_y=-1.45, right_y=1.55) == 0.0  # 0.05m 왼쪽 → 그대로


def test_conditions_off():
  assert _run(CloseLeadCentering(), lead_present=False) == 0.0
  assert _run(CloseLeadCentering(), d_rel=30.0) == 0.0  # 멀면 안 함
  assert _run(CloseLeadCentering(), v_ego=60 / 3.6, d_rel=10.0) == 0.0  # 고속이면 안 함
  assert _run(CloseLeadCentering(), left_prob=0.4) == 0.0  # 차선 불확실
  assert _run(CloseLeadCentering(), left_y=-0.5, right_y=1.5) == 0.0  # 차로 폭 2.0m 비정상


def test_driver_or_blinker_yields_immediately():
  c = CloseLeadCentering()
  assert _run(c) < 0
  assert c.update(0.05, V, True, 5.0, -0.9, 1.8, 0.95, 0.9, True) == 0.0


def test_smooth_onset():
  c = CloseLeadCentering()
  first = c.update(0.05, V, True, 5.0, -0.9, 1.8, 0.95, 0.9, False)
  assert -MAX_CORRECTION * 0.2 < first < 0  # 한 번에 확 꺾지 않음


def test_curve_and_stop_off():
  assert _run(CloseLeadCentering(), model_curv=0.02) == 0.0     # 교차로·급커브
  assert _run(CloseLeadCentering(), v_ego=0.3) == 0.0           # 거의 멈춤
  assert _run(CloseLeadCentering(), left_y=float("nan")) == 0.0


def test_fades_out_with_speed():
  a, b = _run(CloseLeadCentering(), d_rel=8.0, v_ego=20 / 3.6), _run(CloseLeadCentering(), d_rel=8.0, v_ego=30 / 3.6)
  assert a < b < 0
  assert _run(CloseLeadCentering(), d_rel=8.0, v_ego=36 / 3.6) == 0.0


def test_driver_pushing_right_keeps_correction():
  # 12/24 19:42: 운전자가 오른쪽으로 밀다 놓으면 다시 왼쪽으로 갔음
  c = CloseLeadCentering()
  held = _run(c)
  now = _run(c, left_y=-1.35, right_y=1.35, pushing_right=True)   # 밀어서 가운데로 옴
  assert abs(now - held) < 1e-9
  assert _run(c, left_y=-1.35, right_y=1.35) > held / 100          # 놓으면 서서히 0으로
  c = CloseLeadCentering()
  _run(c)
  assert abs(_run(c, n=200, left_y=-1.75, right_y=0.95, pushing_right=True)) < 1e-4   # 너무 오른쪽까지 밀면 지키지 않음


def test_lead_gone_releases_smoothly():
  c = CloseLeadCentering()
  held = _run(c)
  one = c.update(0.01, V, False, 0.0, -0.9, 1.8, 0.95, 0.9, False)
  assert held < one < 0 and one < held * 0.98
  assert abs(_run(c, n=200, lead_present=False)) < 1e-6


def _controls(monkeypatch, left_y, right_y, torque=0.0, pressed=False, **st):
  from types import SimpleNamespace as NS

  import pytest
  pytest.importorskip("msgq")   # 콤마4·빌드된 환경에서만
  from openpilot.cereal import log
  from openpilot.junpilot import store
  from openpilot.selfdrive.controls.controlsd import Controls
  monkeypatch.setattr(store, "get_settings", lambda: {"close_lead_center": True, **st})
  c = Controls.__new__(Controls)

  class SM(dict):
    valid = {"radarState": True}
  c.sm = SM(radarState=NS(leadOne=NS(present=True, dRel=5.0)))
  cs = NS(vEgo=V, steeringPressed=pressed, steeringTorque=torque, leftBlinker=False, rightBlinker=False)
  m = NS(laneLines=[NS(y=[-4.0]), NS(y=[left_y]), NS(y=[right_y]), NS(y=[4.0])], laneLineProbs=[0.5, 0.9, 0.9, 0.5],
         meta=NS(laneChangeState=log.LaneChangeState.off))
  out = 0.0
  for _ in range(300):
    out = c.jp_close_lead_center(cs, m, 0.0)
  return out


def test_controlsd_direction_and_switches(monkeypatch):
  assert _controls(monkeypatch, -0.9, 1.8) < -0.001                                   # 음수 = 오른쪽
  assert _controls(monkeypatch, -0.9, 1.8, steer_stock=True, op1_first=True) < -0.001  # 다른 스위치와 따로
  assert _controls(monkeypatch, -0.9, 1.8, close_lead_center=False) == 0.0
  assert _controls(monkeypatch, -0.9, 1.8, torque=300, pressed=True) == 0.0           # 왼쪽으로 돌림 → 양보
  assert _controls(monkeypatch, -0.9, 1.8, torque=-300, pressed=True) < -0.001
