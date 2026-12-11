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
