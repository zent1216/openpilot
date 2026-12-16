"""차로 가운데 학습: 장난감 차량 모델로 닫힌 고리 시험 (실차 검증 아님)."""
import numpy as np

from openpilot.junpilot.lane_learn import LaneLearn, bin_key, lane_error, A_MAX, K_MAX, C_MAX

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
  assert ll.bins["S1"]["c"] > before + 0.1


def test_limits_and_safety_conditions():
  ll = LaneLearn()
  toy = Toy(bias=1.0, k=5.0)  # 아주 센 버릇이어도 상한을 넘지 않음
  run(ll, toy, 200)
  assert abs(ll.bins["S1"]["c"]) <= C_MAX + 1e-9
  assert abs(ll.acc) <= A_MAX + 1e-9
  # 흐린 차선이면 보정이 천천히 0으로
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
