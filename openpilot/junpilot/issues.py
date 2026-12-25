"""준파일럿: 주행 중 이상 상황 모으기 (표시·기록 전용, 제어에는 쓰지 않는다).

운전자가 시각을 기억하지 않아도 되게, 문제일 수 있는 순간을 스스로 기록하고 '지금 이상해요' 표시도 같이 남긴다.
수집기가 10Hz로 Frame을 넣어 준다. 기준에 걸린 순간을 모으는 것이라 문제가 아닌 것도 섞일 수 있다.

종류
  steer_loose   커브에서 조향 힘이 풀려 핸들이 목표에서 튀어 풀림
  line_cross    커브에서 차 옆면이 안쪽 선에 닿거나 넘음
  steer_shake   저속에서 핸들이 잘게 떨림
  hard_brake    롱컨이 급하게 감속
  driver_brake  롱컨 중 운전자가 직접 브레이크
  op_alert      오파 경고 (주의·위험)
  op_off        운전자가 끄지 않았는데 오파가 꺼짐
  mark          운전자가 직접 표시
"""
import json
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone

from openpilot.junpilot import store

KPH = 3.6
KST = timezone(timedelta(hours=9))
FILE = "issues.json"
KEEP_DAYS = 7
KEEP_MAX = 500
MERGE_TIME = 20.0     # s, 같은 종류가 이 안에 또 나오면 한 건으로 묶고 횟수를 올림
NEW_DRIVE_GAP = 30 * 60.0

GROUP = {"steer_loose": "steer", "line_cross": "steer", "steer_shake": "steer", "hard_brake": "brake", "driver_brake": "brake",
         "op_alert": "alert", "op_off": "alert", "mark": "mark"}
TITLE = {"steer_loose": "커브에서 핸들 힘이 풀렸어요", "line_cross": "커브에서 안쪽 선을 밟았어요", "steer_shake": "저속에서 핸들이 떨렸어요",
         "hard_brake": "급하게 감속했어요", "driver_brake": "직접 브레이크를 밟았어요", "op_alert": "오파 경고가 떴어요",
         "op_off": "오파가 스스로 꺼졌어요", "mark": "내가 표시한 순간"}
SERIOUS = {"steer_loose", "hard_brake", "op_off"}

HALF_WIDTH = 0.95     # m


@dataclass
class Frame:
  t: float                 # 단조 시계 (초)
  v: float = 0.0
  a: float = 0.0
  lat: bool = False        # 오파 조향 중
  long: bool = False       # 롱컨 중
  engaged: bool = False
  brake: bool = False
  gas: bool = False
  blinker: bool = False
  button: bool = False
  pressed: bool = False
  angle: float = 0.0       # 실제 핸들 각도 (왼쪽 +)
  target: float = 0.0      # 오파 목표 각도
  lane_l: float = 0.0      # 왼쪽 선 (음수)
  lane_r: float = 0.0
  prob_l: float = 0.0
  prob_r: float = 0.0
  lead: bool = False
  lead_d: float = 0.0
  lead_rel: float = 0.0
  cut_d: float = 0.0       # 옆에서 들어오는 차 거리 (0이면 없음)
  alert: str = ""          # 주의·위험 경고 문구만


class Detector:
  """Frame을 받아 이상 상황을 돌려준다: (종류, 세부값 dict) 목록."""

  def __init__(self):
    self.hist: deque[Frame] = deque(maxlen=31)   # 약 3초
    self.cross_t = 0.0
    self.cross_max = 0.0
    self.brake_from: Frame | None = None
    self.brake_min = 0.0
    self.last_long_t = -1e9
    self.last_driver_t = -1e9
    self.last_alert = ""
    self.cut: tuple[float, float] = (-1e9, 0.0)
    self.loose_t = -1e9
    self.shake_t = -1e9

  def update(self, f: Frame) -> list[tuple[str, dict]]:
    if not all(math.isfinite(x) for x in (f.t, f.v, f.a, f.angle, f.target, f.lane_l, f.lane_r, f.lead_d, f.lead_rel, f.cut_d)):
      return []
    p = self.hist[-1] if self.hist else None
    if p is not None and not 0.0 < f.t - p.t < 1.0:   # 시간이 건너뛰면 처음부터
      self.hist.clear()
      self.cross_t, self.cross_max, self.brake_from = 0.0, 0.0, None
      p = None
    dt = f.t - p.t if p is not None else 0.0
    self.hist.append(f)
    out: list[tuple[str, dict]] = []
    if f.cut_d > 0:
      self.cut = (f.t, f.cut_d)
    if f.brake or f.gas or f.button:
      self.last_driver_t = f.t
    out += self._steer(f)
    out += self._line(f, dt)
    out += self._brake(f, p)
    # 오파 경고: 문구가 새로 뜰 때 한 번
    if f.alert and f.alert != self.last_alert:
      out.append(("op_alert", {"alert": f.alert}))
    self.last_alert = f.alert
    if p is not None and p.engaged and not f.engaged and f.v > 5.0 and f.t - self.last_driver_t > 1.0:
      out.append(("op_off", {}))
    return out

  def _steer(self, f: Frame) -> list:
    out = []
    # 핸들 풀림: 목표는 그대로 큰데 핸들이 0.6초 안에 가운데 쪽으로 튐
    old = [h for h in self.hist if f.t - h.t <= 0.6 and h.lat]
    if (f.lat and f.v > 3.0 and not f.blinker and abs(f.target) > 30.0 and old and f.t - self.loose_t > 0.5 and
        f.target * f.angle > 0):
      top = max(old, key=lambda h: abs(h.angle))
      drop = abs(top.angle) - abs(f.angle)
      tgt_drop = abs(top.target) - abs(f.target)
      if not all(h.pressed for h in old) and drop > 12.0 and tgt_drop < 0.4 * drop and abs(f.target) - abs(f.angle) > 12.0:
        self.loose_t = f.t
        out.append(("steer_loose", {"from": round(abs(top.angle)), "to": round(abs(f.angle))}))
    # 저속 떨림: 3초 동안 핸들이 작게 여러 번 왔다 갔다
    if len(self.hist) == self.hist.maxlen and f.t - self.shake_t > 3.0:
      h = list(self.hist)
      if all(x.lat and 1.0 < x.v < 9.0 and not x.pressed and not x.blinker for x in h):
        d = [b.target - a.target for a, b in zip(h, h[1:], strict=False)]
        big = [x for x in d if abs(x) > 0.6]
        rev = sum(1 for a, b in zip(big, big[1:], strict=False) if a * b < 0)
        extra = sum(abs(x) for x in d) - abs(h[-1].target - h[0].target)
        if rev >= 7 and extra > 25.0:   # 12/21 떨리던 로그 39~64도, 평소 정체 10~24도
          self.shake_t = f.t
          out.append(("steer_shake", {"moves": rev, "deg": round(extra)}))
    return out

  def _line(self, f: Frame, dt: float) -> list:
    right = f.angle < 0
    gap, prob = (f.lane_r, f.prob_r) if right else (-f.lane_l, f.prob_l)
    ok = (f.lat and f.v > 6.0 and abs(f.angle) > 8.0 and prob > 0.4 and not f.blinker and not f.pressed and
          0.3 < gap < HALF_WIDTH - 0.03)
    if ok:
      self.cross_t += dt
      self.cross_max = max(self.cross_max, HALF_WIDTH - gap)
      return []
    out = []
    if self.cross_t >= 0.5:
      out.append(("line_cross", {"over_cm": round(self.cross_max * 100), "sec": round(self.cross_t, 1)}))
    self.cross_t, self.cross_max = 0.0, 0.0
    return out

  def _brake(self, f: Frame, p: Frame | None) -> list:
    out = []
    # 직접 브레이크: 롱컨 중(또는 끄자마자)이었는데 운전자가 밟음
    if p is not None and f.brake and not p.brake and f.t - self.last_long_t < 0.4 and f.v > 2.0:
      out.append(("driver_brake", self._around(f)))
    if f.long and not f.brake:
      self.last_long_t = f.t
    # 급감속: 롱컨이 -2.5보다 세게. 끝날 때 한 건으로 기록
    if f.long and f.a < -2.5 and (self.brake_from is not None or f.v > 3.0):
      if self.brake_from is None:
        self.brake_from = max((h for h in self.hist if f.t - h.t <= 1.5), key=lambda h: h.v)
        self.brake_ctx = self._around(f)
        self.brake_min = 0.0
      self.brake_min = min(self.brake_min, f.a)
    elif self.brake_from is not None and (f.a > -1.0 or not f.long):
      out.append(("hard_brake", {"v0": round(self.brake_from.v * KPH), "v1": round(f.v * KPH), "decel": round(-self.brake_min, 1),
                                 **self.brake_ctx}))
      self.brake_from = None
    return out

  def _around(self, f: Frame) -> dict:
    d: dict = {}
    if f.t - self.cut[0] < 1.0 and self.cut[1] < 15.0:
      d["cut_d"] = round(self.cut[1])
    if f.lead:
      d["lead_d"] = round(f.lead_d)
      d["lead_rel"] = round(f.lead_rel * KPH)
    return d


def detail(i: dict) -> str:
  """목록 두 번째 줄."""
  k, d = i.get("type"), i.get("data", {})
  parts = [f"{i.get('kph', 0)}km/h"]
  if k == "hard_brake":
    parts = [f"{d.get('v0', 0)}→{d.get('v1', 0)}km/h", f"최대 감속 {d.get('decel', 0)}"]
  if i.get("count", 1) > 1:
    parts.append(f"{i['count']}번")
  if k == "steer_loose":
    parts.append(f"핸들 {d.get('from', 0)}→{d.get('to', 0)}도")
  elif k == "line_cross":
    parts.append(f"최대 {d.get('over_cm', 0)}cm 넘음")
  elif k == "op_alert":
    parts.append(d.get("alert", ""))
  if "cut_d" in d:
    parts.append(f"옆 차가 {d['cut_d']}m 앞에서 들어옴")
  elif "lead_d" in d:
    rel = d.get("lead_rel", 0)
    parts.append(f"앞차 {d['lead_d']}m" + (f", {-rel}km/h 느림" if rel <= -5 else ""))
  if d.get("note"):
    parts.append(d["note"])
  return " · ".join(p for p in parts if p)


class IssueLog:
  """issues.json 보관. 최근 7일, 최대 500건."""

  def __init__(self, wall=time.time):  # noqa: TID251  날짜 표시용 벽시계
    self.wall = wall
    self.lock = threading.Lock()
    raw = store.load(FILE, {})
    self.items: list[dict] = [i for i in raw.get("items", []) if isinstance(i, dict) and "id" in i and i.get("type") in GROUP] \
      if isinstance(raw, dict) else []
    self.dirty = False
    self.saved_t = 0.0

  def _prune(self, now: float):
    self.items = [i for i in self.items if now - i["wall"] < KEEP_DAYS * 86400][-KEEP_MAX:]

  def add(self, kind: str, v: float, data: dict) -> dict:
    now = self.wall()
    callback = getattr(self, "on_event", None)
    if callback is not None:
      callback(kind)
    with self.lock:
      for i in reversed(self.items):
        if now - i.get("last", i["wall"]) > MERGE_TIME or i["wall"] > now:
          break
        if kind != "mark" and i["type"] == kind and (kind != "op_alert" or i["data"].get("alert") == data.get("alert")):
          i["count"] = i.get("count", 1) + 1
          i["last"] = now
          for key in ("over_cm", "decel"):
            if data.get(key, 0) > i["data"].get(key, 0):
              i["data"].update(data)
          self.dirty = True
          return i
      prev = self.items[-1] if self.items else None
      drive = prev["drive"] if prev and 0 <= now - prev.get("last", prev["wall"]) < NEW_DRIVE_GAP else int(now)
      n = max((i["id"] for i in self.items), default=0) + 1
      item = {"id": n, "type": kind, "wall": now, "last": now, "kph": round(v * KPH), "count": 1, "drive": drive, "data": data}
      self.items.append(item)
      self._prune(now)
      self.dirty = True
      return item

  def flush(self, t: float, force: bool = False):
    """플래시에 자주 쓰지 않게 10초에 한 번만 저장."""
    with self.lock:
      if not self.dirty or (not force and t - self.saved_t < 10.0):
        return
      self.saved_t, self.dirty = t, False
      items = json.loads(json.dumps(self.items))
    store.save(FILE, {"items": items})

  def remove(self, ids: list[int] | None):
    with self.lock:
      self.items = [] if ids is None else [i for i in self.items if i["id"] not in ids]
      self.dirty = True

  def public(self) -> list[dict]:
    """새 것부터. 화면에 그대로 보여 줄 문구를 함께 준다."""
    now = self.wall()
    with self.lock:
      self._prune(now)
      return [{"id": i["id"], "type": i["type"], "group": GROUP[i["type"]], "serious": i["type"] in SERIOUS, "wall": int(i["wall"]),
               "time": datetime.fromtimestamp(i["wall"], KST).strftime("%H:%M:%S"),
               "day": datetime.fromtimestamp(i["wall"], KST).strftime("%m/%d"), "drive": i["drive"], "count": i.get("count", 1),
               "title": TITLE[i["type"]], "detail": detail(i)} for i in reversed(self.items)]

  def text(self, ids: list[int] | None = None, version: str = "") -> str:
    """Claude에게 붙여 넣을 글."""
    rows = [i for i in self.public() if ids is None or i["id"] in ids]
    head = "준파일럿 이상 상황" + (f" ({version})" if version else "")
    return "\n".join([head] + [f"- {i['day']} {i['time']} {i['title']} · {i['detail']}" for i in reversed(rows)])


def frame_from(sm, t: float) -> Frame:
  cs, cc, ss = sm["carState"], sm["carControl"], sm["selfdriveState"]
  lead, md = sm["radarState"].leadOne, sm["modelV2"]
  lines, probs = md.laneLines, md.laneLineProbs
  ok = len(lines) > 2 and len(probs) > 2 and len(lines[1].y) > 0 and len(lines[2].y) > 0
  alert = ""
  if str(ss.alertStatus).split(".")[-1] in ("userPrompt", "critical") and ss.alertText1:
    from openpilot.junpilot.alerts_ko import translate
    alert = translate(str(ss.alertText1))
  return Frame(
    t=t, v=float(cs.vEgo), a=float(cs.aEgo), lat=bool(cc.latActive), long=bool(cc.longActive), engaged=bool(ss.enabled),
    brake=bool(cs.brakePressed), gas=bool(cs.gasPressed), blinker=bool(cs.leftBlinker or cs.rightBlinker),
    button=len(cs.buttonEvents) > 0, pressed=bool(cs.steeringPressed), angle=float(cs.steeringAngleDeg),
    target=float(cc.actuators.steeringAngleDeg), lane_l=float(lines[1].y[0]) if ok else 0.0, lane_r=float(lines[2].y[0]) if ok else 0.0,
    prob_l=float(probs[1]) if ok else 0.0, prob_r=float(probs[2]) if ok else 0.0,
    lead=bool(lead.present), lead_d=float(lead.dRel), lead_rel=float(lead.vRel),
    cut_d=float(getattr(cs, "junpilotCutInDist", 0.0)) if getattr(cs, "junpilotCutInSpeed", 0.0) > 0 else 0.0, alert=alert)


def data_file() -> str:
  return os.path.join(store.data_dir(), FILE)
