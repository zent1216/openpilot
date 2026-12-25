"""차로 가운데 학습: 장난감 차량 모델로 닫힌 고리 시험 (실차 검증 아님)."""
import numpy as np

from openpilot.junpilot.lane_learn import LaneLearn, bin_key, lane_error, A_MAX, K_MAX, C_MAX, NO_LINE_A

DT = 0.01
XS = list(np.linspace(0, 60, 33))


def lines(pos: float, width: float = 3.4):
  """차가 가운데에서 pos(m, 오른쪽 +)에 있을 때 차선 y (오른쪽 +, 직선)."""
  ly = [-width / 2 - pos] * len(XS)
  ry = [width / 2 - pos] * len(XS)
  return XS, ly, XS, ry


class Toy:
  """오파 모델 흉내: 상황마다 가운데에서 bias만큼 비켜 가려는 버릇. add_acc(+ 왼쪽)는 위치를 왼쪽(-)으로 민다."""

  def __init__(self, bias: float, k: float = 0.5):
    self.bias, self.k, self.pos, self.vel = bias, k, bias, 0.0

  def step(self, add_acc: float):
    # 모델은 bias로 되돌리려 함(스프링+감쇠), 우리 보정(+ 왼쪽)은 위치를 왼쪽(-)으로 민다
    acc = -self.k * (self.pos - self.bias) - 1.2 * self.vel - add_acc
    self.vel += acc * DT
    self.pos += self.vel * DT


def run(ll: LaneLearn, toy: Toy, secs: float, v=15.0, curv=0.0, press=None, p=0.9):
  errs = []
  for i in range(int(secs / DT)):
    lx, ly, rx, ry = lines(toy.pos)
    pressed = bool(press and press(i * DT))
    k = ll.update(DT, v, True, True, curv, lx, ly, rx, ry, p, p, False, False, pressed)
    toy.step(-k * v * v)  # 오파 곡률 + = 오른쪽 → 왼쪽 가속도는 -k·v²
    errs.append(toy.pos)
  return errs


def test_bin_keys():
  assert bin_key(0.0, 15) == "S1"
  assert bin_key(0.01, 25) == "R2s2"   # 오파 곡률 + = 오른쪽 커브
  assert bin_key(-0.02, 5) == "L3s0"


def test_lane_error_sign():
  e, w = lane_error(*lines(0.3), v=20)
  assert abs(e - 0.3) < 1e-6 and abs(w - 3.4) < 1e-6


def test_learns_to_center_and_remembers():
  ll = LaneLearn()
  toy = Toy(bias=0.30)  # 오른쪽으로 30cm 붙는 버릇
  errs = run(ll, toy, 120)
  assert abs(np.mean(errs[:100])) > 0.25
  assert abs(np.mean(errs[-1000:])) < 0.05  # 2분 뒤에는 가운데 5cm 안
  c = ll.bins["S1"]["c"]
  assert c > 0  # 오른쪽 버릇 → 왼쪽 보정 기억
  # 다음 주행: 기억한 값으로 처음부터 거의 가운데
  ll2 = LaneLearn(ll.to_dict())
  errs2 = run(ll2, Toy(bias=0.30), 15)
  assert abs(np.mean(errs2[-500:])) < abs(np.mean(errs[:500]))


def test_curve_bins_separate():
  ll = LaneLearn()
  run(ll, Toy(bias=0.25), 60, curv=0.01)    # 오른쪽 커브(오파 곡률 +)에서 안쪽(오른쪽)으로 파고듦 (12/15 로그: +25cm)
  run(ll, Toy(bias=-0.25), 60, curv=-0.01)  # 왼쪽 커브에서 안쪽(왼쪽)으로 파고듦
  assert ll.bins[bin_key(0.01, 15)]["c"] > 0   # 왼쪽으로 밀어 줌
  assert ll.bins[bin_key(-0.01, 15)]["c"] < 0


def test_press_boosts_bin():
  ll = LaneLearn()
  toy = Toy(bias=0.4)
  run(ll, toy, 1.0)
  before = ll.bins["S1"]["c"]
  run(ll, toy, 0.5, press=lambda t: t > 0.2)
  assert ll.bins["S1"]["press"] == 1
  assert ll.bins["S1"]["c"] > before + 0.05  # 12/25: 한 번에 배우는 양을 절반으로


def test_limits_and_safety_conditions():
  ll = LaneLearn()
  toy = Toy(bias=1.0, k=5.0)  # 아주 센 버릇이어도 상한을 넘지 않음
  run(ll, toy, 200)
  assert abs(ll.bins["S1"]["c"]) <= C_MAX + 1e-9
  assert abs(ll.acc) <= A_MAX + 1e-9
  # 흐린 차선이면 보정이 천천히 0으로
  run(ll, toy, 5, p=0.2)
  assert abs(ll.acc) <= NO_LINE_A + 1e-6  # 잠깐은 배운 치우침만 작게 유지
  run(ll, toy, 10, p=0.2)
  assert abs(ll.acc) < 0.01
  # 꺼지면 0
  assert ll.update(DT, 20, True, False, 0.0, *lines(0.3), 0.9, 0.9, False, False, False) == 0.0
  # 곡률 상한
  ll.acc = 10.0
  k = ll.update(DT, 5.0, True, True, 0.0, *lines(0.0), 0.2, 0.2, False, False, False)
  assert abs(k) <= K_MAX


def test_self_check_cuts_bad_bin():
  ll = LaneLearn()
  b = ll._bin("S1")
  b.update(base_n=3000, base_abs=0.05, c=0.3, use_n=2999, use_abs=0.2)
  ll._check(b, 0.2)
  assert b["c"] == 0.15 and b["cut"] == 1 and b["g"] == 0.5


def test_sign_matches_openpilot_convention():
  """12/15 실차 로그: 조향각 + (왼쪽) ↔ 오파 곡률 −. 차가 오른쪽에 있으면 왼쪽으로 = 오파 곡률을 음수로 더해야 한다."""
  ll = LaneLearn()
  k = 0.0
  for _ in range(300):
    k = ll.update(DT, 15.0, True, True, 0.0, *lines(0.4), 0.9, 0.9, False, False, False)
  assert k < 0
  ll = LaneLearn()
  for _ in range(300):
    k = ll.update(DT, 15.0, True, True, 0.0, *lines(-0.4), 0.9, 0.9, False, False, False)
  assert k > 0


def test_yields_fast_when_driver_steers_or_turning():
  """12/15 20:40: 교차로 좌회전 때 핸들이 버팀 → 운전자가 잡거나 급회전이면 보정을 1초 안에 뺀다."""
  ll = LaneLearn()
  run(ll, Toy(bias=0.4), 30)
  before = abs(ll.acc)
  assert before > 0.1
  for _ in range(5):  # 0.05초 잡음
    ll.update(DT, 15.0, True, True, 0.0, *lines(0.4), 0.9, 0.9, False, False, True)
  assert abs(ll.acc) < before
  for _ in range(50):
    ll.update(DT, 15.0, True, True, 0.0, *lines(0.4), 0.9, 0.9, False, False, True)
  assert abs(ll.acc) < 1e-6
  ll2 = LaneLearn()
  run(ll2, Toy(bias=0.4), 30)
  for _ in range(100):  # 반경 30m 좌회전
    k = ll2.update(DT, 8.0, True, True, -0.033, *lines(0.4), 0.9, 0.9, False, False, False)
  assert abs(k) < 1e-6


def _replay_0927(ll):
  import json
  import os
  d = json.load(open(os.path.join(os.path.dirname(__file__), "fixtures", "lane_learn_0927.json")))
  xs = d["xs"]
  return [ll.update(DT, v, bool(lat), True, mc, xs, ly, xs, ry, lp, rp, bool(bl), bool(lc), bool(pr))
          for v, lat, mc, ly, ry, lp, rp, bl, lc, pr, _ in d["rows"]]


def _seeded(bins):
  from openpilot.junpilot.lane_learn import VERSION, _new_bin
  data = {"v": VERSION, "bins": {}}
  for k, c in bins.items():
    b = _new_bin()
    b.update(c=c, n=5000)
    data["bins"][k] = b
  return LaneLearn(data)


def test_real_log_0927_bin_edge_does_not_flap():
  """12/16 09:27 실제 로그 (30km/h, 반경 약 500m): 모델 곡률이 직진/완만 커브 경계를 오가는데, 두 칸에 반대로 배운 값
  (차 로그에서 거꾸로 계산: 직진 -0.045, 왼쪽 완만 +0.047)이 번갈아 쓰여 보정이 1.5초마다 뒤집혔음 (핸들 ±3도)."""
  out = _replay_0927(_seeded({"S0": -0.045, "L1s0": 0.047}))
  tv = sum(abs(b - a) for a, b in zip(out, out[1:], strict=False))
  assert max(abs(x) for x in out) < 1.0e-3, max(abs(x) for x in out)   # 예전 코드 2.0e-3
  assert tv < 10e-3, tv                                                # 예전 코드 47e-3, 곡률 평균 없으면 12e-3


def test_bin_mix_is_continuous_across_edges():
  # 칸 경계를 지나도 섞은 보정이 뚝 끊기지 않음 (곡률 경계, 속도 경계 둘 다)
  from openpilot.junpilot.lane_learn import bin_weights
  vals = {"S1": -0.3, "L1s1": 0.3, "L2s1": 0.6, "S2": 0.2, "L1s2": -0.2}
  def mix(curv, v):
    w = bin_weights(curv, v)
    assert abs(sum(x for _, x in w) - 1.0) < 1e-9
    return sum(vals.get(k, 0.0) * x for k, x in w)
  for v in (15.0, 19.4, 20.0):
    prev = None
    for i in range(400):
      m = mix(-i * 0.00005, v)
      if prev is not None:
        assert abs(m - prev) < 0.05, (v, i)  # 딱 잘라 고르면 한 번에 0.3~0.6씩 뜀
      prev = m
  prev = None
  for i in range(200):
    m = mix(-0.001, 14.0 + i * 0.05)
    if prev is not None:
      assert abs(m - prev) < 0.05, i
    prev = m


def test_low_speed_curvature_limit():
  # 저속에서는 같은 옆 가속도라도 핸들 각도로 크게 나와서 곡률 상한을 낮춤
  from openpilot.junpilot.lane_learn import k_limit
  assert k_limit(30 / 3.6) < 0.001
  assert k_limit(80 / 3.6) == K_MAX
  ll = _seeded({"S0": 0.8})
  for _ in range(800):
    k = ll.update(DT, 30 / 3.6, True, True, 0.0, *lines(0.0), 0.9, 0.9, False, False, False)
  assert abs(k) <= k_limit(30 / 3.6) + 1e-9


def test_old_model_data_is_dropped():
  # 1.0 이전 모델(버전 3까지)에서 배운 값은 쓰지 않음
  from openpilot.junpilot.lane_learn import VERSION, _new_bin
  bins = {k: dict(_new_bin(), c=0.2) for k in ("S0", "L1s0", "S1", "R2s2")}
  for v in (1, 2, 3):
    assert LaneLearn({"v": v, "bins": bins}).bins == {}
  assert set(LaneLearn({"v": VERSION, "bins": bins}).bins) == set(bins)


def test_narrow_lane_and_jam_speed_are_corrected():
  # 12/25: 폭 2.4m(로그의 35%)와 15km/h에서도 왼쪽 치우침을 오른쪽(+)으로 되돌림
  xs = [0.0, 10.0, 20.0, 30.0]
  for v, w in ((15 / 3.6, 2.8), (12.0, 2.4)):
    ll = LaneLearn()
    left_by = 0.2   # 차가 왼쪽으로 0.2m → 차선 가운데가 오른쪽(+)
    for _ in range(1000):
      k = ll.update(DT, v, True, True, 0.0, xs, [left_by - w / 2] * 4, xs, [left_by + w / 2] * 4, 0.9, 0.9, False, False, False)
    assert k > 0.0003, (v, w, k)


def test_correction_grows_slowly_but_lets_go_fast():
  # 보정이 커지는 쪽(반대쪽으로 뒤집히는 것 포함)은 초당 K_RATE까지만, 운전자가 잡으면 빨리 0으로
  # (47km/h: 옆 가속도 변화 제한만으로는 곡률이 초당 0.003까지 바뀌는 속도)
  max_rate = 0.002  # 1/m 초당 (설계값을 여기 고정: 코드 상수를 가져오면 상수가 틀려도 통과함)
  ll = _seeded({"S1": 0.8})
  ks = [ll.update(DT, 13.0, True, True, 0.0, *lines(0.0), 0.9, 0.9, False, False, False) for _ in range(100)]
  assert max(abs(b - a) for a, b in zip([0.0] + ks, ks, strict=False)) <= max_rate * DT + 1e-12
  for _ in range(400):
    k = ll.update(DT, 13.0, True, True, 0.0, *lines(0.0), 0.9, 0.9, False, False, False)
  assert abs(k) > 0.0005
  for _ in range(50):  # 0.5초 잡기
    k = ll.update(DT, 13.0, True, True, 0.0, *lines(0.0), 0.9, 0.9, False, False, True)
  assert abs(k) < 1e-4


def curved(pos: float, curv: float, width: float = 3.4):
  """차가 가운데에서 pos(오른쪽 +)이고 길이 curv(오른쪽 +)로 굽었을 때 차선."""
  mid = [curv * x * x / 2 - pos for x in XS]
  return XS, [m - width / 2 for m in mid], XS, [m + width / 2 for m in mid]


def test_centered_car_in_curve_is_not_pushed_inside():
  """12/25: 길이 휜 만큼을 '왼쪽에 있음'으로 읽고 커브 안쪽으로 밀던 버그. 가운데로 잘 돌고 있으면 밀지 않는다."""
  for v, curv in ((10., .01), (14., .006), (22., .003), (10., -.01), (22., -.003)):
    e, _ = lane_error(*curved(0., curv), v, curv)
    assert abs(e) < 0.01
    ll = LaneLearn()
    k = 0.
    for _ in range(1500):
      k = ll.update(DT, v, True, True, curv, *curved(0., curv), .9, .9, False, False, False)
    assert abs(k) * v * v < 0.02


def test_low_speed_does_not_wind_up():
  """저속은 핸들 상한 때문에 다 못 미는데, 학습값이 뒤에서 끝까지 쌓였다가 속도가 붙으면 풀려 나오지 않게."""
  ll = LaneLearn()
  v = 20 / 3.6
  for _ in range(20000):
    ll.update(DT, v, True, True, 0., *lines(-.3), .9, .9, False, False, False)
  assert abs(ll.bins["S0"]["c"]) < 0.08


def _left_bias(ll, secs, lp, rp, pos=-.25, v=9., jump=0.):
  k = 0.
  for _ in range(int(secs / DT)):
    lx, ly, rx, ry = lines(pos)
    k = ll.update(DT, v, True, True, 0., lx, [y + jump for y in ly], rx, ry, lp, rp, False, False, False)
  return k


def test_one_line_keeps_centering():
  for lp, rp in ((.9, .1), (.1, .9)):
    ll = LaneLearn()
    a = _left_bias(ll, 10, .9, .9)
    n = dict(ll.bins["S0"])
    b = _left_bias(ll, 5, lp, rp)
    assert a > 0 and b > .5 * a                    # 왼쪽에 있으면 계속 오른쪽으로
    assert ll.bins["S0"]["c"] == n["c"]            # 짐작한 값은 배우지 않음
    assert abs(_left_bias(ll, 15, lp, rp)) < 1e-5  # 오래되면 놓음


def test_one_line_jump_is_ignored():
  """보이던 왼쪽 줄이 옆 차로 줄로 바뀌면 따라가지 않는다."""
  ll = LaneLearn()
  _left_bias(ll, 10, .9, .9, pos=0.)
  assert abs(_left_bias(ll, 5, .9, .1, pos=0., jump=-3.)) < 1e-4


def test_no_line_holds_only_learned_bias_then_releases():
  ll = LaneLearn()
  _left_bias(ll, 60, .9, .9)
  c = ll.bins["S0"]["c"]
  assert c < 0
  k = _left_bias(ll, 5, .1, .1)
  assert 0 < k <= abs(c) / 81. + 1e-4
  assert abs(_left_bias(ll, 10, .1, .1)) < 1e-5


def test_lost_curve_releases_even_under_deceleration():
  from openpilot.junpilot.lane_learn import K_RATE_DOWN
  for side in (-1, 1):
    for established in (False, True):
      ll = _seeded({"S1": -side * .12})
      c = side * .008 if established else 0.
      for _ in range(200):
        ll.update(DT, 15., True, True, c, *curved(-side * .25 if established else 0., c), .9, .9, False, False, False)
      prev = side * ll.k_out
      assert prev > 0.
      bins = {k: b.copy() for k, b in ll.bins.items()}
      for i in range(150):
        c = side * .006 if i < 10 or established else 0.
        out = side * ll.update(DT, 15 - .04 * i, True, True, c, *lines(0.), .1, .1, False, False, False)
        assert 0 <= out <= prev and prev - out <= K_RATE_DOWN * DT + 1e-12
        if i == 0:
          assert out < prev
        prev = out
      assert prev == 0. and ll.bins == bins


def test_diverging_lines_are_not_learned():
  ll = LaneLearn()
  lx, ly, rx, ry = lines(0.)
  for _ in range(100):
    ll.update(DT, 15., True, True, 0., lx, ly, rx, [y + x * .3 for x, y in zip(rx, ry)], .95, .95, False, False, False)
  assert not ll.bins and ll.k_out == 0.


def test_invalid_probability_does_not_trigger_single_line_or_press_learning():
  for p in (float("nan"), -1., 1.1):
    ll = LaneLearn()
    before = _left_bias(ll, 3, .9, .9)
    bins = {k: b.copy() for k, b in ll.bins.items()}
    for i in range(150):
      k = ll.update(DT, 9., True, True, 0., *lines(-.3), p, .9, False, False, i == 0)
      assert 0 <= k <= before
      before = k
    assert before == 0. and ll.bins == bins


def test_lane_change_discards_previous_lane_until_reacquired():
  for bl, lc in [(True, False), (False, True)]:
    ll = _seeded({"S1": -.12})
    for _ in range(100):
      ll.update(DT, 15., True, True, 0., *lines(0.), .9, .9, False, False, False)
    before = ll.k_out
    assert 0 <= ll.update(DT, 15., True, True, 0., *lines(0.), .9, .9, bl, lc, False) < before
    for _ in range(100):
      ll.update(DT, 15., True, True, 0., *lines(0.), .1, .1, False, False, False)
    assert ll.k_out == 0. and not ll.hist
    for _ in range(100):
      ll.update(DT, 15., True, True, 0., *lines(0.), .9, .9, False, False, False)
    assert ll.k_out > 0.


def test_low_speed_model_wiggle_is_not_a_curve():
  """저속 직진에서 모델 곡률이 잔잔히 흔들릴 때(반경 250m쯤)는 배운 치우침을 유지하고, 같은 곡률도 빠르면 커브로 보고 푼다."""
  for v, hold in ((8., True), (15., False)):
    ll = LaneLearn()
    for _ in range(6000):
      ll.update(DT, v, True, True, 0., *lines(-.25), .9, .9, False, False, False)
    k = 0.
    for i in range(400):
      k = ll.update(DT, v, True, True, .004 * np.sin(i * .06), *lines(-.25), .1, .1, False, False, False)
    assert (k > 1e-5) if hold else abs(k) < 1e-6
  ll = LaneLearn()   # 느려도 진짜로 굽은 곳에서는 푼다
  for _ in range(6000):
    ll.update(DT, 8., True, True, 0., *lines(-.25), .9, .9, False, False, False)
  for _ in range(400):
    k = ll.update(DT, 8., True, True, .012, *lines(-.25), .1, .1, False, False, False)
  assert abs(k) < 1e-6
