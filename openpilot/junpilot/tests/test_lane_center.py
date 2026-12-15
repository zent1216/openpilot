from openpilot.junpilot import lane_center as lc
from openpilot.junpilot.lane_center import LaneCenter, describe, lane_position

DT = 0.01
V = 25.0


def _step(c, pos=0.10, n=1, v=V, offset=0.0, **kw):
  args = dict(active=True, enabled=True, left_p=0.9, right_p=0.9, model_curv=0.0, blinker=False, lane_change=False, pressed=False)
  args.update(kw)
  out = 0.0
  for _ in range(n):
    out = c.update(DT, v, args["active"], args["enabled"], offset, -1.75 - pos, 1.75 - pos, args["left_p"], args["right_p"],
                   args["model_curv"], args["blinker"], args["lane_change"], args["pressed"])
  return out


def test_position_sign():
  assert lane_position(-1.9, 1.6)[0] > 0  # 오른쪽으로 치우침
  assert abs(lane_position(-1.75, 1.75)[0]) < 1e-9


def test_pushes_left_when_right_and_stays_small():
  c = LaneCenter()
  k = _step(c, pos=0.10, n=1000)
  assert k > 0
  assert k * V * V <= lc.A_MAX + 1e-9
  assert abs(k) <= lc.K_MAX


def test_rate_limited_no_jump():
  c = LaneCenter()
  prev = 0.0
  for _ in range(2000):
    k = _step(c, pos=0.4)
    assert abs(k - prev) * V * V <= lc.A_RATE * DT + 1e-9
    prev = k


def test_offset_moves_target():
  c = LaneCenter()
  assert _step(c, pos=0.0, offset=0.05, n=1000) > 0  # 목표가 왼쪽 5cm인데 가운데에 있으면 왼쪽(+)으로 민다
  c = LaneCenter()
  # 가운데에서 왼쪽 5cm(pos=-0.05)에 있으면 목표와 같아서 거의 0
  assert abs(_step(c, pos=-0.05, offset=0.05, n=1000)) < 1e-6


def test_disabled_or_inactive_returns_zero():
  c = LaneCenter()
  _step(c, n=500)
  assert _step(c, enabled=False) == 0.0
  _step(c, n=500)
  assert _step(c, active=False) == 0.0
  assert c.acc == 0.0 and c.i == 0.0


def test_pauses_and_decays_when_conditions_bad():
  c = LaneCenter()
  _step(c, n=1500)
  held = c.acc
  assert held > 0
  _step(c, n=100, blinker=True)  # 1초: 그대로 유지
  assert abs(c.acc - held) < 1e-9
  _step(c, n=1000, blinker=True)  # 2초 넘으면 천천히 0으로
  assert 0 <= c.acc < held
  _step(c, n=10000, blinker=True)
  assert c.acc == 0.0


def test_ignores_low_speed_sharp_curve_bad_lines():
  for kw in ({"v": 5.0}, {"model_curv": 0.01}, {"left_p": 0.3}, {"pressed": True}, {"lane_change": True}):
    c = LaneCenter()
    assert _step(c, n=500, **kw) == 0.0


def test_ignores_jump():
  c = LaneCenter()
  _step(c, pos=0.05, n=500)
  f = c.pos_f
  _step(c, pos=1.2, n=1)  # 차선 변경·합류로 튀면 무시
  assert c.pos_f == f


def test_describe():
  assert "부족" in describe(None, True)
  assert "오른쪽" in describe({"pos_cm": 9.0, "acc": 0.0}, False)
  assert "잘 지키고" in describe({"pos_cm": 0.5, "acc": 0.03}, True)


def test_settings_have_calibration_section():
  from openpilot.junpilot.store import JUNPILOT_SETTINGS, validate_setting
  from openpilot.junpilot.setting_help import help_for
  for k in ("lane_center", "curve_steer", "steer_timing", "speed_cal"):
    assert JUNPILOT_SETTINGS[k]["section"] == "보정"
  assert JUNPILOT_SETTINGS["lane_offset"]["section"] == "보정"
  for k in ("lane_center", "lane_offset", "curve_steer", "steer_timing", "speed_cal"):
    assert help_for(k)
  assert validate_setting("lane_offset", -15) == -15


def test_steer_stock_default_on():
  # 12/15: 커브 안쪽·직진 오른쪽 쏠림 신고 → 기본은 순정 조향(준파일럿 조향 보정 모두 끔)
  from openpilot.junpilot.store import JUNPILOT_SETTINGS
  assert JUNPILOT_SETTINGS["steer_stock"]["default"] is True
  assert JUNPILOT_SETTINGS["steer_stock"]["section"] == "보정"
  assert JUNPILOT_SETTINGS["center_learn"]["default"] is True and JUNPILOT_SETTINGS["center_learn"]["section"] == "주행"
