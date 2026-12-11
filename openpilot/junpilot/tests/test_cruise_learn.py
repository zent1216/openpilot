from openpilot.junpilot import cruise_learn as cl
from openpilot.junpilot.gap import AutoGap


def _u(lr, t, **kw):
  base = {"cruise": True, "v_ego": 15.0, "k_max": 0.0, "curve_limited": False, "camera_active": False, "accel_pressed": False,
          "decel_pressed": False, "gas_pressed": False, "gap_pressed": False, "cur_gap": 3, "has_lead": True}
  base.update(kw)
  return lr.update(t, **base)


def test_curve_learning_from_buttons_and_gas(tmp_path):
  lr = cl.CruiseLearner(str(tmp_path / "c.json"))
  assert _u(lr, 0.0, k_max=0.01, curve_limited=True, accel_pressed=True) == "curve1"
  assert lr.curve_lat_adj(0.01) == cl.CURVE_STEP
  assert _u(lr, 1.0, k_max=0.01, curve_limited=True, accel_pressed=True) is None  # 연달아 배우지 않음
  t = 10.0
  for _ in range(150):  # 커브 감속 중 가속 페달 1.5초
    _u(lr, t, k_max=0.01, curve_limited=True, gas_pressed=True)
    t += 0.01
  assert abs(lr.curve_lat_adj(0.01) - 2 * cl.CURVE_STEP) < 1e-9
  assert _u(lr, 20.0, k_max=0.004, decel_pressed=True) == "curve0"
  assert lr.curve_lat_adj(0.004) == -cl.CURVE_STEP
  assert lr.curve_lat_adj(0.001) == 0.0  # 직선은 상관없음


def test_margin_and_gap(tmp_path):
  lr = cl.CruiseLearner(str(tmp_path / "c.json"))
  for i in range(8):
    _u(lr, i * 4.0, camera_active=True, accel_pressed=True)
  assert lr.margin_adj() == cl.MARGIN_CLIP[1]
  assert lr.gap_for(10, True) is None
  _u(lr, 100.0, v_ego=10, gap_pressed=True, cur_gap=4)
  _u(lr, 101.0, v_ego=10, cur_gap=1)
  _u(lr, 101.6, v_ego=10, cur_gap=1)  # 1.5초 뒤 계기판 단계를 배움
  assert lr.gap_for(10, True) == 1 and lr.gap_for(10, False) is None
  lr.save()
  lr2 = cl.CruiseLearner(lr.path)
  assert lr2.gap_for(10, True) == 1 and lr2.margin_adj() == cl.MARGIN_CLIP[1]
  d = cl.describe(lr.path)
  assert not d["empty"] and d["gap"][0]["gap"] == 1
  lr2.reset()
  assert cl.describe(lr.path)["empty"]


def test_autogap_uses_learned_gap():
  g = AutoGap()
  t = 0.0
  for _ in range(100):
    out = g.update(t, 25.0, True, 3, True, learned=1)
    t += 0.05
  assert out == 1


def test_fine_tune_and_verify(tmp_path):
  lr = cl.CruiseLearner(str(tmp_path / "c.json"))
  t = 0.0
  for _ in range(cl.FULL_CURVE):  # 완전 적용까지
    _u(lr, t, k_max=0.01, curve_limited=True, accel_pressed=True)
    t += 4
    _u(lr, t)  # 커브 끝
    t += 1
  assert lr.status("curve1", lr.curve_n["1"], cl.FULL_CURVE).startswith("완전 적용")
  before = lr.curve_lat_adj(0.01)
  _u(lr, t, k_max=0.01, curve_limited=True, accel_pressed=True)  # 완전 적용 뒤 또 고침 → 절반 폭
  assert abs(lr.curve_lat_adj(0.01) - before - cl.CURVE_STEP / 2) < 1e-9
  t += 4
  _u(lr, t)
  assert lr.status("curve1", lr.curve_n["1"], cl.FULL_CURVE).startswith("1회 세밀 보정 중")
  for _ in range(cl.STABLE_PASSES):  # 손대지 않고 커브 감속 구간을 3초씩 지나감
    t += 1
    for _ in range(30):
      _u(lr, t, k_max=0.01, curve_limited=True)
      t += 0.1
    _u(lr, t)
  assert lr.status("curve1", lr.curve_n["1"], cl.FULL_CURVE).startswith("안정")
  d = cl.describe(lr.path) if lr.save() is None else None
  assert d["fine_total"] == 1 and d["pass_total"] == cl.STABLE_PASSES


def _upd(lr, t, **kw):
  kw.setdefault("k_max", 0.01)
  return _u(lr, t, **kw)


def test_gas_through_curve_learns_from_real_lateral_accel(tmp_path):
  """커브 감속을 가속 페달로 이기고 지나가면, 그때 실제 횡가속도(2.8)까지 허용치를 크게 옮긴다."""
  lr = cl.CruiseLearner(str(tmp_path / "c.json"))
  t = 0.0
  for i in range(200):   # 2초 동안 페달, 최대 횡가속도 2.8
    _upd(lr, t, curve_limited=True, gas_pressed=True, base_lat=2.2, lat_now=2.0 + 0.8 * min(i / 150, 1.0))
    t += 0.01
  got = _upd(lr, t, curve_limited=True, base_lat=2.2, lat_now=2.5)
  assert got == "curve1"
  adj = lr.curve_lat_adj(0.01)
  assert adj > cl.CURVE_STEP          # 1세대 고정 폭(0.15)보다 크게
  assert adj <= 0.6 + 1e-9            # 증거(2.8 - 2.2)를 넘지 않음


def test_decel_button_lowers_toward_current_lateral_accel(tmp_path):
  lr = cl.CruiseLearner(str(tmp_path / "c.json"))
  got = _upd(lr, 0.0, k_max=0.01, decel_pressed=True, base_lat=2.2, lat_now=2.0)
  assert got == "curve1"
  assert -0.6 <= lr.curve_lat_adj(0.01) < -cl.CURVE_STEP   # 목표 0.9*2.0-2.2 = -0.4 쪽으로
  # 이미 그만큼 낮은데 또 -를 눌러도 증거가 반대면 배우지 않음
  lr2 = cl.CruiseLearner(str(tmp_path / "d.json"))
  lr2.curve["1"] = -0.8
  assert _upd(lr2, 0.0, decel_pressed=True, base_lat=2.2, lat_now=2.0) is None


def test_planner_never_exceeds_lateral_ceiling():
  from openpilot.junpilot import speed
  lim = speed.curve_limit(20.0, [20.0] * 3, [0.6] * 3, [0.0, 10.0, 20.0],
                          min(max(2.6 + 0.3 + 0.8, 1.0), speed.MAX_CURVE_LAT), 1.1)
  assert abs(lim ** 2 * (0.6 / 20.0) - speed.MAX_CURVE_LAT) < 1e-6
