"""커브 안쪽 선 지키기: 모의주행은 '안쪽으로 붙는 모델'을 흉내 낸 단순 모형이라 실차 성능을 뜻하지 않는다."""
import ast
import collections
import itertools
import json
import math
import os
import random
from types import SimpleNamespace as NS

import pytest

from openpilot.junpilot import live_settings, op_first, store
from openpilot.junpilot.inner_guard import A_MAX, FRAC_MAX, InnerGuard

DT = 0.05
XS = [i * 1.5 for i in range(20)]


def sim(radius=40., v=8., width=3.6, bias=0.55, reach=2.0, on=True, noise=0.04, prob=0.6, secs=14., edge=None, sign=1., seed=1):
  """sign +1 오른쪽 커브. y는 차로 가운데 기준 오른쪽 +, bias 만큼 안쪽을 원하는 모델. (안쪽 여유들, 보정 횡가속도들)"""
  rnd = random.Random(seed)
  g, y, psi, k = InnerGuard(), 0., 0., 0.
  delay = collections.deque([0.] * 8, maxlen=8)   # 0.4초 지연 (조향 + 다듬기)
  gaps, accs, outs = [], [], []
  for i in range(int(secs / DT)):
    t = i * DT
    kr = min(max(t - 2., 0.) / 2., 1.) / radius   # 2~4초에 커브로 들어감
    want = bias * kr * radius
    a, b = 2. / (v * reach) ** 2, 2. / (v * reach)
    km = kr + a * (want - y) - b * psi            # 모델: reach 초 뒤 원하는 자리로
    nz = rnd.gauss(0., noise)
    lane = [0.5 * (kr) * x * x - psi * x for x in XS]
    r = [width / 2 - y + p + nz for p in lane]
    l = [-width / 2 - y + p + nz for p in lane]
    el = edge if edge is not None else width / 2 + 0.5
    L, R = (l, r) if sign > 0 else ([-q for q in r], [-q for q in l])
    c = g.update(DT, v, on, True, False, sign * km, XS, L, R, prob, prob, 0.2, 0.2, -el, el)
    assert c * sign <= 0.                          # 안쪽으로 미는 일은 없음
    assert abs(c) <= min(A_MAX / v ** 2, FRAC_MAX * abs(km)) + 1e-9
    delay.append(km + sign * c)
    k = delay[0]
    psi += v * (k - kr) * DT
    y += v * psi * DT
    if t > 7.:
      gaps.append(width / 2 - y)
      outs.append(width / 2 + y)
    accs.append(abs(c) * v * v)
  return gaps, accs, outs


@pytest.mark.parametrize("sign", [1., -1.])
@pytest.mark.parametrize("reach", [1.5, 2.0, 2.8])
def test_moves_off_inner_line_without_oscillation(sign, reach):
  before = sim(on=False, sign=sign, reach=reach, bias=1.0)[0]
  gaps, accs, outs = sim(sign=sign, reach=reach, bias=1.0)
  assert sum(before) / len(before) < 0.9
  assert sum(gaps) / len(gaps) > sum(before) / len(before) + 0.12
  assert max(gaps[-80:]) - min(gaps[-80:]) < 0.08  # 4초 동안 출렁이지 않음
  assert min(outs) > 1.6
  assert max(abs(p - q) for p, q in itertools.pairwise(accs)) <= 0.4 * DT + 0.03


def test_nothing_when_already_centered():
  _, accs, _ = sim(bias=0.0)
  assert max(accs) < 0.03


def test_no_room_outside_does_nothing():
  _, accs, _ = sim(bias=1.0, edge=1.1)     # 바깥 도로 끝이 가까움
  assert max(accs) == 0.
  gaps, _, outs = sim(bias=0.5, width=2.7)  # 좁은 길: 가운데보다 바깥으로 안 감
  assert min(outs) > 1.2 and max(gaps[-40:]) < 1.5


def test_faint_line_does_nothing():
  assert max(sim(bias=1.0, prob=0.2)[1]) == 0.


def _one(g, n=40, **kw):
  a = dict(v=8., enabled=True, active=True, blocked=False, model_curv=0.02, x=XS, left=[-2.5] * 20, right=[0.7] * 20,
           p_left=.6, p_right=.6, std_left=.2, std_right=.2, edge_left=-4., edge_right=3.)
  a.update(kw)
  return [g.update(DT, **a) for _ in range(n)][-1]


def test_fades_when_blocked_and_off_immediately():
  g = InnerGuard()
  c = _one(g)
  assert c < -0.003
  half = _one(g, 20, blocked=True)
  assert c < half < 0.                      # 깜빡이·차선 변경·운전자: 천천히 풀림
  assert _one(g, 80, blocked=True) == 0.
  _one(g)
  assert _one(g, 1, enabled=False) == 0. and g.acc == 0.


def test_direction_flip_never_pushes_inward():
  g = InnerGuard()
  _one(g)
  for _ in range(60):
    assert _one(g, 1, model_curv=-0.02, left=[-1.8] * 20, right=[1.8] * 20) >= 0.  # 왼쪽 커브에서 왼쪽(-)으로 밀면 안 됨


def test_straight_and_bad_input():
  assert _one(InnerGuard(), model_curv=0.0008) == 0.
  assert _one(InnerGuard(), model_curv=math.nan) == 0.
  assert _one(InnerGuard(), right=[math.nan] * 20) == 0.
  assert _one(InnerGuard(), right=[]) == 0.
  assert _one(InnerGuard(), v=30.) == 0.


def test_real_ramp_1222_pushes_outward():
  rows = json.load(open(os.path.join(os.path.dirname(__file__), "fixtures", "inner_ramp_1222.json")))["rows"]
  g, out = InnerGuard(), []
  for r in rows:
    out.append((g.update(DT, r["v"], True, True, False, r["k"], r["x"], r["l"], r["r"], *r["q"]), r["v"], r["r"][0]))
  close = [abs(c) * v * v for c, v, gap in out[40:] if gap < 0.9]
  assert all(c <= 0. for c, *_ in out)
  assert len(close) > 60 and sum(close) / len(close) > 0.25


def _controlsd_method():
  """controlsd는 콤마에서만 불러올 수 있어 실제 함수 코드만 꺼내 돌린다."""
  root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
  tree = ast.parse(open(os.path.join(root, "selfdrive/controls/controlsd.py"), encoding="utf-8").read())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "jp_inner_guard")
  ns = {"math": math, "DT_CTRL": 0.01, "LaneChangeState": NS(off=0)}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "controlsd", "exec"), ns)
  calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "jp_inner_guard"]
  assert len(calls) == 1
  return ns["jp_inner_guard"]


def _model(right=0.7):
  def ln(y):
    return NS(x=XS, y=[y] * 20)

  return NS(laneLines=[ln(-6.), ln(-2.5), ln(right), ln(5.)], laneLineProbs=[0., .6, .6, 0.], laneLineStds=[.2] * 4,
            roadEdges=[ln(-4.), ln(3.)], meta=NS(laneChangeState=0))


def test_controlsd_switch(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  f = _controlsd_method()
  cs = NS(vEgo=8., leftBlinker=False, rightBlinker=False, steeringPressed=False)

  def run(me, n=200, m=None):
    return [f(me, cs, m or _model(), 0.02, True) for _ in range(n)][-1]

  def me():
    return NS(sm=NS(updated={"modelV2": True}))

  assert store.get_settings()["inner_guard"] is False and run(me()) == 0.   # 기본 꺼짐
  store.set_settings({"inner_guard": True, "op1_first": True})
  assert op_first.enabled() and run(me()) < -0.003                          # 1.0 조향 우선과 따로 켜짐
  a = me()
  run(a)
  assert -0.0003 <= f(a, cs, _model(), 0.001, True) <= 0.                   # 커브가 풀리면 보정도 바로 작아짐
  assert f(a, cs, _model(), -0.02, True) == 0.                              # 반대 커브
  assert f(a, cs, _model(), 0.02, True) <= 0.
  assert f(a, cs, _model(), 0.02, False) == 0.                              # 조향 꺼지면 0
  assert run(me(), m=NS()) == 0.                                            # 입력 이상
  assert not live_settings.allowed("inner_guard", "stop") and not live_settings.allowed("inner_guard", "drive")
