"""커브 안쪽 여유 스스로 배우기: 판단·되돌리기 규칙 검사. 만든 커브로 돌린 것이라 실차 효과를 뜻하지 않는다."""
import ast
import json
import math
import os
from types import SimpleNamespace as NS

import pytest
import requests

from openpilot.junpilot import inner_learn as il
from openpilot.junpilot import store
from openpilot.junpilot.inner_guard import HALF_WIDTH, MARGIN, REAR_CUT, InnerGuard
from openpilot.junpilot.tests.test_tracker import srv  # noqa: F401

DT = 0.05
K = 0.01


def curve(g, clear, out=0.8, who="op", on=True, k=K, secs=4., v=12., turning=False, prob=.8, press=0.):
  """안쪽 여유 clear, 바깥쪽 여유 out 으로 커브 하나를 돌고 직선으로 나온다."""
  inner, outer = HALF_WIDTH + REAR_CUT * abs(k) + clear, HALF_WIDTH + out
  yl, yr = (-outer, inner) if k > 0 else (-inner, outer)
  n = int(secs / DT)
  for i in range(n + 5):
    c = k if i < n else 0.0
    g.observe(DT, v, c, yl, yr, prob, prob, .1, .1, -5., 5., who == "op", who == "press" or i < press / DT, turning, on)


def many(g, n, *a, **kw):
  for _ in range(n):
    curve(g, *a, **kw)


@pytest.mark.parametrize("k", [K, -K])
def test_measures_who_and_clearance(k):
  g = il.InnerLearn()
  curve(g, 0.3, k=k)
  curve(g, 0.5, k=k, who="me")
  curve(g, 0.4, k=k, who="press")     # 오파가 켜져 있어도 내가 계속 잡고 돌면 내 운전
  curve(g, 0.2, k=k, on=False)
  curve(g, 0.2, k=k, press=0.6)
  assert [c["mid"] for c in g.op] == [0.3, 0.2] and "help" not in g.op[0] and g.op[1]["help"] == 1
  assert [c["mid"] for c in g.me] == [0.5, 0.4] and [c["mid"] for c in g.off] == [0.2]
  assert g.op[0]["out"] == 0.8


def test_skips_turns_short_narrow_and_faint():
  g = il.InnerLearn()
  curve(g, 0.1, turning=True)
  curve(g, 0.1, secs=0.8)
  curve(g, 0.1, prob=0.1)
  curve(g, 0.1, out=0.2)      # 폭 2.4m 미만
  curve(g, 0.1, v=3.)
  g.observe(DT, math.nan, K, -2., 1., .8, .8, .1, .1, -5., 5., True, False, False, True)
  assert not g.op and not g.me and not g.dirty


def test_widens_when_op_touches_then_keeps_if_better():
  g = il.InnerLearn(wall=lambda: 1000.)
  many(g, il.NEED - 1, -0.05)
  assert g.margin == MARGIN
  curve(g, -0.05)
  assert g.margin == pytest.approx(MARGIN + il.STEP) and g.test["up"]
  many(g, il.NEED, 0.2)
  assert g.test is None and g.margin == pytest.approx(MARGIN + il.STEP)
  assert [e["why"] for e in g.log] == ["touch", "ok"]
  many(g, 40, 0.2)
  assert g.margin == pytest.approx(MARGIN + il.STEP)      # 흠이 없으면 더 안 바꿈


def test_reverts_when_worse_and_waits():
  g = il.InnerLearn()
  many(g, il.NEED, 0.05)
  many(g, il.NEED_ME, 0.5, who="me")
  curve(g, 0.05)                                          # 내가 더 나음 → 내 쪽으로
  assert g.margin == pytest.approx(MARGIN + il.STEP) and g.log[-1]["why"] == "me"
  many(g, il.NEED, -0.05)                                 # 바꾼 뒤 선을 밟음
  assert g.margin == MARGIN and g.log[-1]["why"] == "back"
  many(g, il.NEED + 5, -0.05)
  assert g.margin == MARGIN                               # 같은 쪽으로는 한동안 안 바꿈
  many(g, il.WAIT, -0.05)
  assert g.margin > MARGIN


def test_reverts_at_once_when_pushed_outward():
  g = il.InnerLearn()
  many(g, il.NEED, -0.05)
  assert g.margin > MARGIN
  many(g, il.OUT_STOP, 0.6, out=0.1)
  assert g.margin == MARGIN and g.log[-1]["why"] == "back_out"


def test_does_not_copy_worse_driver():
  g = il.InnerLearn()
  many(g, 20, -0.1, who="me")                             # 나도 선을 밟음
  many(g, 40, 0.3)
  assert g.margin == MARGIN and not g.log


def test_narrows_when_near_outer_line():
  g = il.InnerLearn()
  many(g, il.NEED, 0.6, out=0.1)
  assert g.margin == pytest.approx(MARGIN - il.STEP) and g.log[-1]["why"] == "out"


def test_off_only_collects_and_range_is_bounded():
  g = il.InnerLearn()
  many(g, 60, -0.2, on=False)
  assert g.margin == MARGIN and not g.log
  for _ in range(40):
    many(g, il.NEED, -0.2)                                # 계속 밟아도
    assert il.CLIP[0] <= g.margin <= il.CLIP[1]
  assert g.margin > il.CLIP[1] - il.MIN_MOVE
  g = il.InnerLearn()
  for _ in range(40):
    many(g, il.NEED, 0.6, out=0.1)
    assert g.margin >= il.CLIP[0]


def test_saved_values_survive_and_bad_file_is_ignored(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  g = il.InnerLearn()
  many(g, il.NEED + 3, -0.05)
  store.save(il.FILE, g.to_dict())
  h = il.InnerLearn(il.saved())
  assert h.to_dict() == g.to_dict()
  many(h, il.NEED - 3, 0.2)
  assert h.test is None and h.log[-1]["why"] == "ok"      # 다음 주행에서 검증을 이어 감
  for bad in (None, [], {"margin": "x", "op": [1, {}], "test": 3, "block": [], "log": [{"t": 1}]}, {"margin": 9., "op": None}, {"margin": math.nan}):
    b = il.InnerLearn(bad)
    assert il.CLIP[0] <= b.margin <= il.CLIP[1] and not b.op and not b.log
    il.describe(bad, True, True)


def test_describe_text():
  g = il.InnerLearn(wall=lambda: 1000.)
  many(g, il.NEED, -0.05)
  d = il.describe(json.loads(json.dumps(g.to_dict())), True, True)
  assert d["margin_cm"] == 32 and d["base_cm"] == 28 and d["log"][0]["to"] == 32 and "밟아서" in d["log"][0]["text"]
  assert "0/12" in d["state"]
  assert "켜면" in il.describe(None, False, True)["state"] and il.describe(g.to_dict(), True, False)["margin_cm"] == 28


def test_guard_uses_margin():
  def push(margin):
    g = InnerGuard()
    g.margin = margin
    x = [i * 1.5 for i in range(20)]
    for _ in range(60):
      c = g.update(DT, 8., True, True, False, 0.02, x, [.01 * a * a - 2.5 for a in x], [.01 * a * a + 1.1 for a in x], .6, .6, .2, .2, -4., 3.)
    return abs(c)
  assert push(0.45) > push(0.28) > push(0.15) and push(0.45) <= 0.4 / 64 + 1e-9


def _controlsd(name):
  root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
  tree = ast.parse(open(os.path.join(root, "selfdrive/controls/controlsd.py"), encoding="utf-8").read())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
  ns = {"math": math, "os": os, "DT_CTRL": 0.01, "LaneChangeState": NS(off=0)}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "controlsd", "exec"), ns)
  calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == name]
  assert len(calls) == 1
  return ns[name]


def test_controlsd_applies_saves_resets(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  f = _controlsd("jp_inner_learn")
  g = il.InnerLearn()
  many(g, il.NEED, -0.05)
  store.save(il.FILE, g.to_dict())

  def ln(y):
    return NS(y=[y] * 3)
  m = NS(laneLines=[ln(-6.), ln(-1.8), ln(1.2), ln(5.)], laneLineProbs=[.9] * 4, laneLineStds=[.1] * 4, roadEdges=[ln(-5.), ln(5.)],
         meta=NS(laneChangeState=0))
  cs = NS(vEgo=12., leftBlinker=False, rightBlinker=False, steeringPressed=False)
  me = NS(sm=NS(updated={"modelV2": True}), curvature=K, _jp_ig=InnerGuard(), _jp_ig_on=True)
  me._jp_ig.acc = 0.1
  f(me, cs, m, True)
  assert me._jp_ig.margin == MARGIN                       # 보정 중에는 목표를 안 바꿈
  me._jp_ig.acc = 0.0
  for _ in range(100):
    f(me, cs, m, True)
  assert me._jp_ig.margin == pytest.approx(0.32)
  me.curvature, cs.vEgo = 0.0, 12.
  f(me, cs, m, True)
  assert len(me._jp_il.op) == 1
  cs.vEgo = 0.                                            # 멈추면 저장
  for _ in range(101):
    f(me, cs, m, True)
  assert len(il.saved()["op"]) == 1
  open(store._path(il.FILE + ".reset"), "w").close()
  for _ in range(101):
    f(me, cs, m, True)
  assert me._jp_ig.margin == MARGIN and not il.saved()["op"] and not os.path.exists(store._path(il.FILE + ".reset"))
  me._jp_il.margin = 0.4
  store.set_settings({"style_learn": False})
  for _ in range(101):
    f(me, cs, m, True)
  assert me._jp_ig.margin == MARGIN                       # 학습을 끄면 처음 값
  f(NS(), cs, m, True)                                    # 오류가 나도 조용히 지나감


def test_api_shows_and_resets(srv):  # noqa: F811
  _, url, h = srv
  assert requests.get(url + "/api/style", headers=h).json()["inner"]["margin_cm"] == 28
  g = il.InnerLearn()
  many(g, il.NEED, -0.05)
  store.save(il.FILE, g.to_dict())
  store.set_settings({"inner_guard": True})
  d = requests.get(url + "/api/style", headers=h).json()
  assert d["inner"]["margin_cm"] == 32 and d["inner"]["on"] and "gap" in d
  assert requests.post(url + "/api/style/reset", headers=h, json={}).status_code == 200
  assert requests.get(url + "/api/style", headers=h).json()["inner"]["margin_cm"] == 28
  assert os.path.exists(store._path(il.FILE + ".reset"))   # 주행 중이면 제어 쪽도 지우게 함
