"""준파일럿: 쉐도잉 기록기.

운전하는 동안 '모델이 하려던 조향·가감속'과 '내가 실제로 한 조작'을 1초에 10번 가볍게 한 줄씩 남긴다.
NAS 분석기가 이 기록으로 내 운전 습관(커브 조향, 감속 곡선, 앞차 간격, 차선 위치)을 뽑는다.
- 위치(위도·경도·방향)도 같이 남겨서, 자주 다니는 길의 커브를 장소별로 배울 수 있게 한다 (내 NAS·드라이브 안에서만 쓰임).
- 한 줄 = 숫자 배열 하나 (필드 이름은 맨 위 한 줄). 80분 주행에 5MB 안팎.
- 주행 기록(route) 하나당 파일 하나: <data_dir>/shadow/<route>.jsonl. 용량이 넘으면 오래된 것부터 지움.
- 기록 중 오류가 나도 주행에는 영향 없음 (호출하는 쪽에서 예외를 삼킴).
"""
import json
import os
import time

from openpilot.junpilot import store

FIELDS = ["t", "v", "a", "steer_deg", "curv", "curv_model", "a_model", "k_ahead", "drv_tq", "brake", "gas",
          "blinker", "lat", "long", "cruise", "set_kph", "lead", "d_rel", "v_rel", "lane_l", "lane_r", "steer_pressed", "gap", "lat_deg", "lon_deg", "bearing"]
PERIOD = 0.1            # 초
FLUSH_EVERY = 10.0      # 초
MAX_TOTAL = 200 * 1024 * 1024  # 보관 상한
VERSION = 1


def shadow_dir() -> str:
  d = os.path.join(store.data_dir(), "shadow")
  os.makedirs(d, exist_ok=True)
  return d


def path_for(route: str) -> str:
  safe = "".join(c for c in route if c.isalnum() or c in "-_") or "unknown"
  return os.path.join(shadow_dir(), f"{safe}.jsonl")


def prune(limit: int = MAX_TOTAL) -> None:
  d = shadow_dir()
  files = sorted((os.path.getmtime(os.path.join(d, f)), os.path.join(d, f)) for f in os.listdir(d) if f.endswith(".jsonl"))
  total = sum(os.path.getsize(p) for _, p in files)
  while files and total > limit:
    _, p = files.pop(0)
    total -= os.path.getsize(p)
    os.remove(p)


class ShadowLog:
  def __init__(self, route_getter=None):
    self.route_getter = route_getter or (lambda: "")
    self.route = None
    self.buf: list[str] = []
    self.last = -1e9
    self.last_flush = 0.0

  def _r(self, x, n=4):
    return round(float(x), n)

  def update(self, now: float, s: dict) -> None:
    """s: FIELDS 중 t 를 뺀 값들. 0.1초마다 한 줄만 남긴다."""
    if now - self.last < PERIOD:
      return
    self.last = now
    route = self.route_getter() or self.route or ""
    if route != self.route:
      self.flush()
      self.route = route
    row = [self._r(time.time(), 2)] + [self._r(s.get(k, 0.0), 6 if k in ("lat_deg", "lon_deg") else 5) if isinstance(s.get(k, 0.0), float) else int(s.get(k, 0)) for k in FIELDS[1:]]
    self.buf.append(json.dumps(row, separators=(",", ":")))
    if now - self.last_flush >= FLUSH_EVERY:
      self.flush()
      self.last_flush = now

  def flush(self) -> None:
    if not self.buf or not self.route:
      self.buf = []
      return
    p = path_for(self.route)
    new = not os.path.exists(p)
    with open(p, "a") as f:
      if new:
        f.write(json.dumps({"v": VERSION, "fields": FIELDS, "period": PERIOD}, separators=(",", ":")) + "\n")
      f.write("\n".join(self.buf) + "\n")
    self.buf = []
    if new:
      prune()
