"""준파일럿: 내 운전 따라 배우기.

크루즈·롱컨을 안 쓰고 내가 속도를 정하며 달릴 때(핸들 조향은 오파가 해도 됨), 내 운전 습관을 모아서 롱컨·자동 감속의 기준값으로 쓴다.
설정을 하나하나 바꿔 가며 맞추지 않아도 되게 하려는 것.

- 커브: 내가 커브를 지날 때 낸 가장 큰 횡가속도 → 커브 자동 감속 기준
- 차간거리: 앞차를 일정한 간격으로 따라갈 때의 시간 간격 → 롱컨 차간거리 단계
- 출발 가속: 정지에서 출발해 처음 4초 동안의 평균 가속 → 롱컨 가속 반응

값은 정해 둔 범위 안에서만 바뀌고, 표본이 충분히 쌓인 뒤에만 쓴다. 차간거리·가속 반응은 정차 중에만 설정을 바꾼다.
(감속·가속 한도 같은 안전 값은 건드리지 않는다.)
"""
import json
import math
import os
import time

from openpilot.junpilot import store

FILE = "drive_style.json"
KEEP = 40                 # 종류마다 최근 표본을 이만큼만 기억
MIN_CURVE, MIN_GAP, MIN_LAUNCH = 6, 8, 6   # 이만큼 쌓여야 적용
APPLY_EVERY = 600.0       # 초, 설정 바꾸는 간격 (정차 중에만)

# 커브
CURVE_MIN_KPH = 30.0
CURVE_MIN_LAT = 0.7       # m/s², 이보다 작으면 직선으로 봄
CURVE_MIN_TIME = 1.5      # 초, 이만큼 이어져야 한 커브
CURVE_MAX_TIME = 25.0
LAT_CLIP = (1.6, 2.8)     # 배운 허용 횡가속도 범위 (m/s²). 자동 감속 상한(3.2)보다 낮게
LAT_PERCENTILE = 0.8
LAT_RECORD_MIN = 1.2      # m/s², 최대 횡가속도가 이보다 작은 완만한 굽이는 기록하지 않음 (낮은 값이 쌓이면 괜히 많이 줄이게 됨)
# 차간
GAP_MIN_KPH = 30.0
GAP_STEADY_TIME = 5.0
GAP_MAX_VREL = 1.0
GAP_LEVEL_T = {1: 0.6, 2: 1.0, 3: 1.45, 4: 1.9}   # long_mpc.JP_GAP_T_FOLLOW 와 같은 값
# 출발
LAUNCH_WINDOW = 4.0
LAUNCH_NEAR_LEAD = 30.0   # m, 이보다 가까운 앞차가 있으면 내 가속이 아니라 앞차 따라가기라서 버림
LAUNCH_BINS = (0.9, 1.5)  # m/s² 미만이면 천천히, 미만이면 보통, 이상이면 빠름


def _pct(vals: list[float], q: float) -> float:
  s = sorted(vals)
  i = min(int(q * len(s)), len(s) - 1)
  return s[i]


def _median(vals: list[float]) -> float:
  return _pct(vals, 0.5)


class DriveStyle:
  def __init__(self, path: str | None = None):
    self.path = path or os.path.join(store.data_dir(), FILE)
    self.data = self._load()
    self.manual_t = 0.0
    self.curve = None       # [시작 시각, 최대 횡가속도]
    self.gap = None         # [시작 시각, 시간간격 합, 개수, 차 속도 시작]
    self.launch = None      # [시작 시각, 가속 합, 개수, 앞차 가까움]
    self.was_standstill = True
    self.last_apply = -APPLY_EVERY
    self.last_save = 0.0
    self.dirty = False

  def _load(self) -> dict:
    d = store.load(FILE, {}) if self.path == os.path.join(store.data_dir(), FILE) else self._read(self.path)
    for k in ("lat", "gap", "launch"):
      d.setdefault(k, [])
    d.setdefault("applied", {})
    return d

  @staticmethod
  def _read(path: str) -> dict:
    try:
      with open(path) as f:
        return json.load(f)
    except (OSError, ValueError):
      return {}

  def save(self):
    if self.path == os.path.join(store.data_dir(), FILE):
      store.save(FILE, self.data)
    else:
      with open(self.path, "w") as f:
        json.dump(self.data, f, ensure_ascii=False)
    self.dirty = False

  def reset(self):
    self.data = {"lat": [], "gap": [], "launch": [], "applied": {}}
    self.save()

  def _add(self, key: str, value: float):
    if not math.isfinite(value):
      return
    lst = self.data[key]
    lst.append(round(float(value), 3))
    del lst[:-KEEP]
    self.dirty = True

  # 한 번 호출 = 제어 한 프레임 (DT_CTRL 0.01s)
  def update(self, now: float, v: float, a_ego: float, yaw_rate: float, manual: bool, brake: bool, blinker: bool,
             standstill: bool, lead_present: bool, d_rel: float, v_rel: float, curvature: float | None = None) -> None:
    if not manual:
      self.curve = self.gap = self.launch = None
      self.was_standstill = standstill
      return
    kph = v * 3.6
    # --- 커브 ---
    # PV5는 yawRate가 0으로 나오므로, 핸들각으로 구한 곡률이 있으면 그걸 씀
    lat = abs(v * v * curvature) if curvature is not None else abs(v * yaw_rate)
    if kph >= CURVE_MIN_KPH and not blinker and lat >= CURVE_MIN_LAT:
      if self.curve is None:
        self.curve = [now, lat]
      else:
        self.curve[1] = max(self.curve[1], lat)
    elif self.curve is not None:
      dur = now - self.curve[0]
      if CURVE_MIN_TIME <= dur <= CURVE_MAX_TIME and self.curve[1] >= LAT_RECORD_MIN:
        self._add("lat", self.curve[1])
      self.curve = None
    # --- 차간거리 ---
    if (lead_present and kph >= GAP_MIN_KPH and 8.0 < d_rel < 80.0 and abs(v_rel) < GAP_MAX_VREL and not brake and not blinker):
      thw = d_rel / max(v, 0.1)
      if self.gap is None:
        self.gap = [now, 0.0, 0]
      self.gap[1] += thw
      self.gap[2] += 1
    elif self.gap is not None:
      if now - self.gap[0] >= GAP_STEADY_TIME and self.gap[2] > 0:
        self._add("gap", self.gap[1] / self.gap[2])
      self.gap = None
    # --- 출발 가속 ---
    if standstill:
      self.launch = None
    elif self.was_standstill and v < 1.5:
      self.launch = [now, 0.0, 0, False]
    if self.launch is not None and not standstill:
      t0, s, n, near = self.launch
      if lead_present and d_rel < LAUNCH_NEAR_LEAD:
        near = True
      if brake:
        self.launch = None
      elif now - t0 < LAUNCH_WINDOW:
        self.launch = [t0, s + a_ego, n + 1, near]
      else:
        if not near and n > 0 and v > 3.0:
          self._add("launch", s / n)
        self.launch = None
    self.was_standstill = standstill

  # ---- 배운 값 ----
  def lat_limit(self) -> float | None:
    v = self.data["lat"]
    if len(v) < MIN_CURVE:
      return None
    return min(max(_pct(v, LAT_PERCENTILE), LAT_CLIP[0]), LAT_CLIP[1])

  def gap_level(self) -> int | None:
    v = self.data["gap"]
    if len(v) < MIN_GAP:
      return None
    t = _median(v)
    return min(GAP_LEVEL_T, key=lambda k: abs(GAP_LEVEL_T[k] - t))

  def accel_level(self) -> int | None:
    v = self.data["launch"]
    if len(v) < MIN_LAUNCH:
      return None
    a = _median(v)
    return 0 if a < LAUNCH_BINS[0] else (1 if a < LAUNCH_BINS[1] else 2)

  def maybe_apply(self, now: float, v: float) -> dict:
    """정차 중에만 롱컨 가속 반응 설정을 배운 값으로 맞춘다 (차간거리는 안 바꿈). 바뀐 항목을 돌려줌."""
    if v > 0.3 or now - self.last_apply < APPLY_EVERY:
      return {}
    want = {}
    # 차간거리는 바꾸지 않음 (12/16): 정차 중에 배운 단계로 바꾸면 '마지막에 쓴 단계로 시작'이 깨짐
    # (12/15 로그: 시동 직후 3단 → 4단). 시작 단계는 '롱컨 시작 차간거리' 설정이 정함. 배운 값은 AI 화면에 보여 줌
    a = self.accel_level()
    if a is not None:
      want["long_accel"] = a
    if not want:
      return {}
    cur = store.get_settings()
    changes = {k: v2 for k, v2 in want.items() if cur.get(k) != v2}
    self.last_apply = now
    if changes:
      store.set_settings(changes)
      self.data["applied"] = dict(self.data["applied"], **changes, at=int(time.time()))
      self.dirty = True
    return changes

  def maybe_save(self, now: float):
    if self.dirty and now - self.last_save >= 30.0:
      self.last_save = now
      self.save()


def lat_limit_saved() -> float | None:
  """계획기(speed.py)가 읽는 용도: 파일에 저장된 값으로 허용 횡가속도를 계산."""
  v = store.load(FILE, {}).get("lat", [])
  if len(v) < MIN_CURVE:
    return None
  return min(max(_pct(v, LAT_PERCENTILE), LAT_CLIP[0]), LAT_CLIP[1])


def describe() -> dict:
  d = store.load(FILE, {})
  lat, gap, launch = d.get("lat", []), d.get("gap", []), d.get("launch", [])
  names_accel = ["천천히", "보통", "빠름"]

  def prog(n: int, need: int) -> int:
    return min(100, int(100 * n / need))
  lat_v = _pct(lat, LAT_PERCENTILE) if len(lat) >= MIN_CURVE else None
  gap_t = _median(gap) if len(gap) >= MIN_GAP else None
  launch_a = _median(launch) if len(launch) >= MIN_LAUNCH else None
  gl = min(GAP_LEVEL_T, key=lambda k: abs(GAP_LEVEL_T[k] - gap_t)) if gap_t is not None else None
  al = None if launch_a is None else (0 if launch_a < LAUNCH_BINS[0] else (1 if launch_a < LAUNCH_BINS[1] else 2))
  return {
    "curve": {"n": len(lat), "need": MIN_CURVE, "pct": prog(len(lat), MIN_CURVE),
              "value": None if lat_v is None else round(min(max(lat_v, LAT_CLIP[0]), LAT_CLIP[1]), 2)},
    "gap": {"n": len(gap), "need": MIN_GAP, "pct": prog(len(gap), MIN_GAP), "seconds": None if gap_t is None else round(gap_t, 2),
            "level": gl},
    "launch": {"n": len(launch), "need": MIN_LAUNCH, "pct": prog(len(launch), MIN_LAUNCH),
               "accel": None if launch_a is None else round(launch_a, 2), "name": None if al is None else names_accel[al]},
    "applied": d.get("applied", {}),
  }
