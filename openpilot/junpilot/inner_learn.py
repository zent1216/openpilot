"""준파일럿 (넥스트): 커브 안쪽 여유 스스로 배우기.

커브를 하나 지날 때마다 '누가 돌렸나(나/오파)'와 '차 옆면이 안쪽 선·바깥쪽 선에서 얼마나 떨어졌나'를 한 줄로 남기고,
커브 안쪽 선 지키기(inner_guard.py)의 목표 여유(MARGIN)를 승인 없이 조금씩 맞춘다.

1) 비교: 내가 돈 커브와 오파가 돈 커브를 같은 점수로 매긴다 (낮을수록 좋음: 선 밟음, 바깥으로 치우침, 운전자 개입)
2) 판단: 무조건 나를 따라 하지 않는다. 내 점수가 더 나을 때만 내 여유 쪽으로 간다. 오파가 안쪽 선을 자주 밟으면 내 표본이 없어도 넓힌다
3) 적용: 한 번에 최대 4cm, 15~45cm 안에서만. '커브 안쪽 선 지키기'가 켜져 있을 때만 값이 쓰이고 바뀐다
4) 검증: 바꾼 뒤 새 커브 12개를 모아 바꾸기 전과 견준다. 나빠졌으면 되돌리고 한동안 그쪽으로는 안 바꾼다.
   바깥쪽으로 치우친 커브가 2개 나오면 12개를 기다리지 않고 바로 되돌린다

여유가 커져도 보정 크기·변화 속도·'차로 가운데보다 바깥으로 안 감' 제한은 inner_guard.py 그대로다.
길이 달라서 생기는 차이는 걸러내지 못한다. 그래서 한 번에 조금만 바꾸고 다시 견준다.
"""
import math
import time

from openpilot.junpilot import store
from openpilot.junpilot.inner_guard import HALF_WIDTH, MARGIN, MAX_STD, MIN_PROB, REAR_CUT, SPEED

FILE = "inner_learn.json"
CLIP = (0.15, 0.45)       # m, 목표 여유 범위
STEP = 0.04               # m, 한 번에 바꾸는 최대
MIN_MOVE = 0.02           # m, 이보다 작은 차이는 그대로 둠
NEED = 12                 # 바꾸기 전·검증에 필요한 오파 커브 수
NEED_ME = 8               # 내 운전과 비교하는 데 필요한 내 커브 수
KEEP = 80                 # 종류마다 기억하는 최근 커브 수
WORSE = 0.12              # 점수가 이만큼 나빠지면 되돌림
BETTER = 0.05             # 내 점수가 이만큼 나아야 내 쪽으로
TOUCH_SHARE = 0.2         # 오파가 이 비율 넘게 안쪽 선을 밟으면 넓힘
OUT_NEAR = 0.20           # m, 바깥쪽 여유가 이보다 작으면 치우친 것
OUT_STOP = 2              # 검증 중 이만큼 치우치면 바로 되돌림
WAIT = 36                 # 되돌린 뒤 이만큼 커브를 지나기 전에는 같은 쪽으로 안 바꿈

K_ON, K_OFF = 0.003, 0.002   # 1/m, 커브 시작·끝
MIN_TIME, MAX_TIME = 1.5, 40.0   # s
LOST = 0.6                # s, 이만큼 선을 놓치면 커브를 끝냄
MIN_ROOM = 2.4            # m, 차로 폭(안쪽+바깥쪽)이 이보다 좁으면 버림: 고를 자리가 없는 길


def _pct(v: list[float], q: float) -> float:
  s = sorted(v)
  return s[min(int(q * len(s)), len(s) - 1)]


def _mean(v) -> float:
  v = list(v)
  return sum(v) / len(v) if v else 0.0


def cost(c: dict) -> float:
  """커브 하나의 점수. 0이면 흠 없음."""
  s = 1.0 if c["in"] < 0.0 else 0.4 if c["in"] < 0.08 else 0.0
  s += 1.5 if c["out"] < 0.0 else 0.6 if c["out"] < OUT_NEAR else 0.0
  return s + (0.3 if c.get("help") else 0.0)


class InnerLearn:
  def __init__(self, data: dict | None = None, wall=time.time):  # noqa: TID251  날짜 표시용 벽시계
    self.wall = wall
    self.dirty = False
    self._clear()
    self._load(data)
    self.cur: dict | None = None

  def _clear(self):
    self.margin = MARGIN
    self.me: list[dict] = []
    self.op: list[dict] = []       # 켠 상태 + 지금 여유로 오파가 돈 커브
    self.off: list[dict] = []      # 끈 상태로 오파가 돈 커브 (켜기 전과 비교용)
    self.test: dict | None = None  # 검증 중: {"from", "cost", "up"}
    self.block = {"up": 0, "down": 0}
    self.log: list[dict] = []

  def reset(self):
    self._clear()
    self.cur = None
    self.dirty = True

  def _load(self, d):
    """파일이 깨졌으면 그 항목만 처음 값으로."""
    if not isinstance(d, dict):
      return
    def num(x):
      return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
    if num(d.get("margin")):
      self.margin = min(max(float(d["margin"]), CLIP[0]), CLIP[1])
    for k in ("me", "op", "off"):
      v = d.get(k)
      if isinstance(v, list):
        setattr(self, k, [c for c in v if isinstance(c, dict) and all(num(c.get(f)) for f in ("in", "mid", "out"))][-KEEP:])
    t = d.get("test")
    if isinstance(t, dict) and num(t.get("from")) and num(t.get("cost")):
      self.test = {"from": min(max(float(t["from"]), CLIP[0]), CLIP[1]), "cost": float(t["cost"]), "up": bool(t.get("up"))}
    b = d.get("block")
    if isinstance(b, dict):
      self.block = {k: int(b[k]) if num(b.get(k)) else 0 for k in ("up", "down")}
    if isinstance(d.get("log"), list):
      self.log = [e for e in d["log"] if isinstance(e, dict) and all(num(e.get(k)) for k in ("t", "a", "b"))][-30:]

  def to_dict(self) -> dict:
    return {"margin": round(self.margin, 3), "me": self.me, "op": self.op, "off": self.off, "test": self.test,
            "block": self.block, "log": self.log}

  # ---- 커브 하나 재기 (모델이 새로 나올 때마다, 20Hz) ----
  def observe(self, dt: float, v: float, curv: float, y_left: float, y_right: float, p_left: float, p_right: float,
              std_left: float, std_right: float, edge_left: float, edge_right: float,
              lat: bool, pressed: bool, turning: bool, guard_on: bool) -> None:
    """curv는 차가 실제로 도는 곡률(오른쪽 +), turning은 깜빡이·차선 변경."""
    if not all(math.isfinite(z) for z in (v, curv)) or not 0.0 < dt < 0.5:
      self.cur = None
      return
    k, right = abs(curv), curv > 0
    c = self.cur
    if turning or not SPEED[0] <= v <= SPEED[1]:   # 교차로 회전·차선 변경은 통째로 버림
      self.cur = None
      return
    if c is not None and (k < K_OFF or right != c["right"] or guard_on != c["on"]):
      self._finish(c)
      c = self.cur = None
    if c is None:
      if k < K_ON:
        return
      c = self.cur = {"right": right, "on": guard_on, "t": 0.0, "lost": 0.0, "op_t": 0.0, "me_t": 0.0, "op": [], "me": []}
    c["t"] += dt
    s = 1.0 if right else -1.0
    inner, outer = (y_right, y_left) if right else (y_left, y_right)
    prob, std = (p_right, std_right) if right else (p_left, std_left)
    gap, room = s * inner, min(-s * outer, -s * (edge_left if right else edge_right))
    mine = not lat or pressed
    if not (math.isfinite(gap) and math.isfinite(room)) or prob < MIN_PROB or std > MAX_STD or not 0.3 < gap < 2.5 or room < 0.3 or \
       gap + room < MIN_ROOM:
      c["lost"] += dt
      if c["lost"] > LOST:
        self._finish(c)
        self.cur = None
      return
    c["lost"] = 0.0
    c["me_t" if mine else "op_t"] += dt
    c["me" if mine else "op"].append((gap - HALF_WIDTH - REAR_CUT * k, room - HALF_WIDTH))

  def _finish(self, c: dict) -> None:
    total = c["me_t"] + c["op_t"]
    if total < MIN_TIME or c["t"] > MAX_TIME:
      return
    mine = c["me_t"] >= 0.7 * total
    if not mine and c["op_t"] < 1.0:
      return                                       # 반반이면 누구 솜씨인지 모름
    rows = c["me"] if mine else c["op"]
    ins, outs = [r[0] for r in rows], [r[1] for r in rows]
    item = {"in": round(_pct(ins, 0.1), 3), "mid": round(_pct(ins, 0.5), 3), "out": round(_pct(outs, 0.1), 3)}
    if not mine and c["me_t"] > 0.3:
      item["help"] = 1                             # 오파가 도는 중에 내가 손을 댐
    self.dirty = True
    if mine:
      self.me = (self.me + [item])[-KEEP:]
      return
    if not c["on"]:
      self.off = (self.off + [item])[-KEEP:]
      return
    self.op = (self.op + [item])[-KEEP:]
    self.block = {k: max(n - 1, 0) for k, n in self.block.items()}
    self._decide()

  # ---- 바꾸기·검증 ----
  def _change(self, new: float, why: str):
    self.log = (self.log + [{"t": int(self.wall()), "a": round(self.margin, 3), "b": round(new, 3), "why": why}])[-30:]
    self.margin = new
    self.op = []
    self.dirty = True

  def _decide(self) -> None:
    now = _mean(cost(c) for c in self.op)
    if self.test is not None:
      out = sum(1 for c in self.op if c["out"] < OUT_NEAR)
      hurry = self.test["up"] and out >= OUT_STOP
      if not hurry and len(self.op) < NEED:
        return
      t, self.test = self.test, None
      if hurry or now > t["cost"] + WORSE:
        self.block["up" if t["up"] else "down"] = WAIT
        self._change(t["from"], "back_out" if hurry else "back")
      else:                                        # 통과. 검증에 쓴 커브를 다음 판단의 기준으로 이어 씀
        self.log = (self.log + [{"t": int(self.wall()), "a": round(self.margin, 3), "b": round(self.margin, 3), "why": "ok"}])[-30:]
        self.dirty = True
      return
    if len(self.op) < NEED:
      return
    want, why = self._want(now)
    new = min(max(want, self.margin - STEP), self.margin + STEP, CLIP[1])
    new = max(new, CLIP[0])
    if abs(new - self.margin) < MIN_MOVE or self.block["up" if new > self.margin else "down"] > 0:
      return
    self.test = {"from": self.margin, "cost": round(now, 3), "up": new > self.margin}
    self._change(new, why)

  def _want(self, now: float) -> tuple[float, str]:
    touch = _mean(1.0 if c["in"] < 0.0 else 0.0 for c in self.op)
    near_out = _mean(1.0 if c["out"] < OUT_NEAR else 0.0 for c in self.op)
    if near_out >= TOUCH_SHARE:
      return self.margin - STEP, "out"             # 바깥으로 치우치면 여유를 줄임
    if touch >= TOUCH_SHARE:
      return self.margin + STEP, "touch"
    if len(self.me) >= NEED_ME and _mean(cost(c) for c in self.me) + BETTER < now:
      return _pct([c["mid"] for c in self.me], 0.5), "me"
    return self.margin, ""


WHY = {"touch": "오파가 안쪽 선을 자주 밟아서 여유를 넓혔어요", "me": "내가 직접 돈 커브가 더 나아서 그쪽으로 맞췄어요",
       "out": "바깥쪽으로 치우쳐서 여유를 줄였어요", "back": "바꾼 뒤가 더 나빠서 되돌렸어요",
       "back_out": "바깥쪽으로 치우쳐서 바로 되돌렸어요", "ok": "검증을 통과해서 그대로 쓰고 있어요"}


def _group(items: list[dict]) -> dict:
  return {"n": len(items), "touch": round(100 * _mean(1.0 if c["in"] < 0.0 else 0.0 for c in items)) if items else None,
          "cm": round(100 * _pct([c["mid"] for c in items], 0.5)) if items else None}


def describe(data: dict | None, on: bool, learn: bool) -> dict:
  """앱 '내 운전' 화면용. 문구까지 만들어 준다."""
  g = InnerLearn(data)
  if not learn:
    state = "'내 운전 따라 배우기'가 꺼져 있어서 쉬고 있어요"
  elif not on:
    state = "커브를 모으고 있어요. '커브 안쪽 선 지키기'를 켜면 스스로 맞추기 시작해요"
  elif g.test is not None:
    state = f"바꾼 값을 확인하고 있어요 (커브 {len(g.op)}/{NEED}개)"
  elif len(g.op) < NEED:
    state = f"지금 값을 재고 있어요 (커브 {len(g.op)}/{NEED}개)"
  else:
    state = "지금 값이 알맞아서 그대로 두고 있어요"
  log = [{"t": int(e["t"]), "from": round(e["a"] * 100), "to": round(e["b"] * 100), "text": WHY.get(e.get("why"), "")}
         for e in reversed(g.log)]
  return {"on": bool(on and learn), "margin_cm": round((g.margin if learn else MARGIN) * 100), "base_cm": round(MARGIN * 100), "state": state,
          "me": _group(g.me), "op": _group(g.op), "off": _group(g.off), "log": log[:10]}


def saved() -> dict | None:
  return store.load(FILE, None)
