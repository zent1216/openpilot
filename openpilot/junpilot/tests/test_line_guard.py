"""가드레일을 왼쪽 차선으로 착각하는 것 막기 (12/24 19:35 한강대교 1차로 기록의 값으로 확인)."""
from openpilot.junpilot.lane_learn import LaneLearn
from openpilot.junpilot.line_guard import HOLD_M, LineGuard

GOOD = (-1.30, 1.30, .96, .98, .10, .10)
RAIL = (-1.70, 1.35, .60, .92, .35, .18)   # 왼쪽 선만 가드레일 턱으로 옮겨 감


def run(g, row, sec, v=4.0, changing=False):
  for _ in range(round(sec * 20)):
    side = g.update(.05, v, *row, changing)
  return side


def test_guardrail_is_replaced_by_remembered_width():
  g = LineGuard()
  assert run(g, GOOD, 5) == 0
  assert run(g, RAIL, 5) == -1
  ly, ry, lp, _ = g.fix([-1.70, -1.8], [1.35, 1.4], .6, .92)
  assert abs(ly[0] + 1.25) < .02 and ry == [1.35, 1.4] and lp == .92
  assert run(g, GOOD, .1) == 0
  assert g.fix([-1.3], [1.3], .96, .98) == ([-1.3], [1.3], .96, .98)


def test_stop_in_traffic_does_not_give_up():
  g = LineGuard()
  run(g, GOOD, 5)
  run(g, RAIL, 2)
  assert run(g, (-1.5, 1.65, .5, .5, .4, .4), 20, v=0.) == 0   # 섰을 때 두 줄 다 흐려짐
  assert run(g, RAIL, 1) == -1


def test_real_wide_lane_and_long_hold_are_released():
  g = LineGuard()
  run(g, GOOD, 5)
  assert run(g, (-1.70, 1.35, .96, .97, .1, .1), 2) == 0 and g.width > 2.9
  g = LineGuard()
  run(g, GOOD, 5)
  assert run(g, RAIL, HOLD_M / 10 - 2, v=10.) == -1
  assert run(g, RAIL, 4, v=10.) == 0


def test_lane_change_unknown_width_and_right_exit_do_nothing():
  g = LineGuard()
  assert run(g, RAIL, 5) == 0
  run(g, GOOD, 5)
  assert run(g, RAIL, 1, changing=True) == 0
  assert run(g, RAIL, 5) == 0          # 차선 변경 뒤에는 예전 폭을 쓰지 않음
  g = LineGuard()
  run(g, GOOD, 5)
  assert run(g, (-1.35, 1.75, .95, .6, .1, .35), 5) == 0
  assert run(g, (float('nan'), 1.3, .9, .9, .1, .1), .1) == 0


def _push(guard: bool) -> tuple[float, dict]:
  """차가 왼쪽으로 25cm 붙었는데 왼쪽 선이 가드레일로 보일 때 가운데 학습이 미는 쪽 (+ 오른쪽)."""
  g, ll, x = LineGuard(), LaneLearn(), [0., 10., 20., 40.]
  run(g, GOOD, 5)
  for _ in range(100):
    l, r, lp, rp = -1.45, 1.55, .65, .93
    side = g.update(.05, 6., l, r, lp, rp, .35, .15, False)
    ly, ry, a, b = g.fix([l] * 4, [r] * 4, lp, rp) if guard else ([l] * 4, [r] * 4, lp, rp)
    for _ in range(5):
      k = ll.update(.01, 6., True, True, 0., x, ly, x, ry, a, b, False, False, False, learn=not (guard and side))
  return k, ll.bins


def test_center_learning_pushes_back_and_does_not_learn_guess():
  before, _ = _push(False)
  after, bins = _push(True)
  assert after > before + .0002 and after > 0
  assert all(b["c"] == 0. and b["n"] == 0 for b in bins.values())


def test_controlsd_hands_fixed_lines_to_centering():
  from types import SimpleNamespace as NS

  from openpilot.junpilot.tests.test_op_first import _method
  f = _method("selfdrive/controls/controlsd.py", "jp_lines", {"DT_CTRL": .01, "LaneChangeState": NS(off=0)})

  me = NS()
  cs = NS(vEgo=4., leftBlinker=False, rightBlinker=False)

  def model(l, r, lp, rp, ls, rs, frame=0):
    return NS(frameId=frame, laneLines=[NS(y=[-4.]), NS(y=[l, l]), NS(y=[r, r]), NS(y=[4.])], laneLineProbs=[0., lp, rp, 0.],
              laneLineStds=[1., ls, rs, 1.], meta=NS(laneChangeState=0))
  for i in range(100):
    assert f(me, cs, model(*GOOD, i))[4] is False
  for i in range(20):
    for _ in range(15):   # 세 곳이 100Hz로 불러도 모델 한 장은 한 번만 센다
      ly, ry, lp, rp, guessed = f(me, cs, model(*RAIL, 100 + i))
  assert abs(me._jp_lg.held_m - 20 * .05 * 4.) < .01
  assert guessed and abs(ly[0] + 1.25) < .02 and ry == [1.35, 1.35] and lp == rp == .92
  broken = model(*RAIL)
  del broken.laneLineStds
  assert f(NS(), cs, broken) == ([-1.70, -1.70], [1.35, 1.35], .60, .92, False)   # 오류면 모델 차선 그대로
