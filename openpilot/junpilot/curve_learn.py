"""준파일럿: 커브 조향 자가 학습 (2세대).

커브에서 운전자가 핸들을 직접 고쳐 준 만큼을 기억했다가, 비슷한 커브에서 모델 곡률을 그쪽으로 맞춘다.

1세대와 달라진 점
- 칸 나누기 대신 '마디' 사이를 매끄럽게 잇는다: 한 번 고치면 가까운 두 굽기 마디와 두 속도대에 비중을 나눠
  배우고, 적용도 마디 사이를 이어서 하므로 표본이 적어도 비슷한 커브 전체에 효과가 난다.
- 아주 급한 커브(반경 약 17m, 헤어핀) 마디를 더했다.
- 커브를 빠져나오며 운전자가 핸들을 반대로 풀어 준 경우(부호가 반대)도 '덜 꺾어야 했다'로 배운다.
- 타이밍: 운전자가 모델보다 앞서 핸들을 돌리거나 풀면, 그만큼(최대 0.3초) 모델 경로를 미리 따라가도록 배운다.
  적용은 controlsd에서 모델 경로의 τ초 뒤 곡률과 지금 곡률의 차이를 더하는 방식.

안전 장치
- 배율은 0.80~1.20배, 타이밍은 0~0.3초 안에서만. 표본(가중 합)이 FULL_COUNT 쌓여야 온전히 적용.
- 학습값은 모델 원래 곡률 기준이라 학습이 학습을 부추기는 되먹임이 없다.
- 최종 곡률은 그대로 clip_curvature·판다 안전 한도를 거친다.
"""
import json
import math
import os
import time

import numpy as np

from openpilot.junpilot import store

FILE = "curve_learn.json"
KNOTS = (0.002, 0.004, 0.008, 0.015, 0.03, 0.06)    # 1/m. 반경 약 500·250·125·67·33·17m
LOG_KNOTS = np.log(KNOTS)
SPEED_BLEND_KPH = (40.0, 60.0)   # 이 사이에서 저속(s0)·고속(s1) 마디를 섞음
MIN_KPH = 20.0
MIN_CURV = KNOTS[0]
HOLD = 0.5            # 초, 이만큼 이어서 고쳐야 표본으로 씀
MAX_HOLD = 6.0        # 초, 너무 길면(그냥 직접 운전) 버림
RATIO_CLIP = (0.6, 1.4)
SCALE_CLIP = (0.80, 1.20)
ALPHA = 0.4           # 표본 하나(비중 1)가 학습값에 주는 비중
FINE_ALPHA = 0.1      # 완전 적용 뒤 세밀 보정 비중
PASS_HOLD = 2.0       # 초, 고치지 않고 이만큼 지나가면 검증 통과
STABLE_PASSES = 5
FULL_COUNT = 3        # 가중 표본이 이만큼 쌓이면 학습값을 온전히 적용
SAVE_EVERY = 30.0
LEAD_KEY = "_lead"
LEAD_STEPS = (0.0, 0.1, 0.2, 0.3)   # 초, 타이밍 후보
LEAD_MAX = LEAD_STEPS[-1]
LEAD_ALPHA = 0.25
LEAD_FULL = 3
LEAD_GAIN = 0.15      # 앞당긴 쪽이 오차를 이만큼(15%) 넘게 줄여야 타이밍 표본으로 씀


def _speed_weights(v_ego: float) -> list[tuple[int, float]]:
  lo, hi = SPEED_BLEND_KPH
  f = float(np.clip((v_ego * 3.6 - lo) / (hi - lo), 0.0, 1.0))
  return [(si, w) for si, w in ((0, 1.0 - f), (1, f)) if w > 1e-6]


def _curv_weights(a: float) -> list[tuple[int, float]]:
  la = math.log(min(max(a, KNOTS[0]), KNOTS[-1]))
  i = int(np.clip(np.searchsorted(LOG_KNOTS, la, side="right") - 1, 0, len(KNOTS) - 2))
  f = float((la - LOG_KNOTS[i]) / (LOG_KNOTS[i + 1] - LOG_KNOTS[i]))
  return [(ci, w) for ci, w in ((i, 1.0 - f), (i + 1, f)) if w > 1e-6]


def weights(curv: float, v_ego: float) -> list[tuple[str, float]]:
  """곡률·속도가 기대는 마디들과 비중(합 1). 직선·저속이면 빈 목록."""
  a = abs(curv)
  if a < MIN_CURV or v_ego * 3.6 < MIN_KPH:
    return []
  side = "L" if curv > 0 else "R"
  return [(f"{side}{ci}s{si}", wc * ws) for ci, wc in _curv_weights(a) for si, ws in _speed_weights(v_ego)]


def bucket(curv: float, v_ego: float) -> str | None:
  """가장 비중이 큰 마디(검증 통과 세기와 화면 표시용)."""
  w = weights(curv, v_ego)
  return max(w, key=lambda x: x[1])[0] if w else None


def _knot_scale(b: dict) -> float:
  conf = min(b["n"] / FULL_COUNT, 1.0)
  return float(np.clip(1.0 + (b["ratio"] - 1.0) * conf, *SCALE_CLIP))


class CurveLearner:
  def __init__(self, path: str | None = None):
    self.path = path or os.path.join(store.data_dir(), FILE)
    d = self._load()
    self.lead: dict = d.pop(LEAD_KEY, None) or {"sec": 0.0, "n": 0.0}
    self.bins: dict[str, dict] = {k: v for k, v in d.items() if isinstance(v, dict) and "ratio" in v}
    self._win: list[tuple[float, float, float]] = []   # (시각, 모델 곡률, 실제 곡률)
    self._win_side: str | None = None
    self._win_t0 = 0.0
    self._dirty = False
    self._saved_t = time.monotonic()
    self._pass_key: str | None = None
    self._pass_t0 = 0.0
    self._pass_bad = False

  def _load(self) -> dict:
    try:
      with open(self.path) as f:
        d = json.load(f)
      return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
      return {}

  def save(self):
    if not self._dirty:
      return
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    tmp = self.path + ".tmp"
    with open(tmp, "w") as f:
      json.dump({**self.bins, LEAD_KEY: self.lead}, f)
    os.replace(tmp, self.path)
    self._dirty = False

  def reset(self):
    self.bins = {}
    self.lead = {"sec": 0.0, "n": 0.0}
    self._dirty = True
    self.save()

  # ---- 적용 ----
  def scale(self, model_curv: float, v_ego: float) -> float:
    """모델 곡률에 곱할 배율. 배운 적 없는 마디는 1.0으로 섞는다."""
    s = 0.0
    for key, w in weights(model_curv, v_ego):
      b = self.bins.get(key)
      s += w * (_knot_scale(b) if b else 1.0)
    return float(np.clip(s, *SCALE_CLIP)) if s > 0 else 1.0

  def lead_seconds(self) -> float:
    """모델 경로를 미리 따라갈 시간(초). 표본이 쌓인 만큼만."""
    conf = min(self.lead["n"] / LEAD_FULL, 1.0)
    return float(np.clip(self.lead["sec"] * conf, 0.0, LEAD_MAX))

  # ---- 학습 ----
  def update(self, now: float, v_ego: float, model_curv: float, actual_curv: float, lat_active: bool,
             steering_pressed: bool, blinker: bool) -> str | None:
    """매 주기 호출. 표본 하나를 배웠으면 가장 비중 큰 마디 이름을 돌려준다."""
    # 커브 방향은 모델 기준. 직선 근처(곡률 작음)에서 고친 건 쓰지 않는다.
    side = None if abs(model_curv) < MIN_CURV or v_ego * 3.6 < MIN_KPH else ("L" if model_curv > 0 else "R")
    correcting = lat_active and steering_pressed and not blinker and side is not None
    learned = None
    if correcting and self._win_side in (None, side):
      if self._win_side is None:
        self._win_side, self._win_t0 = side, now
      self._win.append((now, model_curv, actual_curv, v_ego))
    else:
      learned = self._finish(now)
      if correcting:  # 반대쪽 커브로 넘어가며 계속 고치는 중이면 새로 시작
        self._win_side, self._win_t0 = side, now
        self._win = [(now, model_curv, actual_curv, v_ego)]

    self._track_pass(now, bucket(model_curv, v_ego) if lat_active and not blinker else None, steering_pressed)

    if learned is not None or (self._dirty and now - self._saved_t > SAVE_EVERY):
      self._saved_t = now
      try:
        self.save()
      except OSError:
        pass
    return learned

  def _track_pass(self, now: float, key: str | None, pressed: bool):
    if key != self._pass_key:
      old = self._pass_key
      if old is not None and not self._pass_bad and now - self._pass_t0 >= PASS_HOLD:
        b = self.bins.get(old)
        if b and b["n"] >= FULL_COUNT:
          b["pass"] = b.get("pass", 0) + 1
          b["pass_since"] = b.get("pass_since", 0) + 1
          self._dirty = True
      self._pass_key, self._pass_t0, self._pass_bad = key, now, False
    if pressed:
      self._pass_bad = True

  def _finish(self, now: float) -> str | None:
    win, t0 = self._win, self._win_t0
    self._win_side, self._win = None, []
    if not win or not (HOLD <= now - t0 <= MAX_HOLD) or len(win) < 5:
      return None
    m = np.array(win)
    t, model, actual, v = m[:, 0], m[:, 1], m[:, 2], m[:, 3]
    if np.mean(np.abs(model)) < MIN_CURV:
      return None
    # 최소제곱 비율: 운전자 곡률 ≈ ratio × 모델 곡률. 반대로 푼 경우 음수 → 하한으로 묶여 '덜 꺾어라'.
    ratio = float(np.clip(np.dot(model, actual) / max(np.dot(model, model), 1e-12), *RATIO_CLIP))
    self._learn_lead(t, model, actual)

    acc: dict[str, float] = {}
    for mc, vv in zip(model, v, strict=True):
      for key, w in weights(mc, vv):
        acc[key] = acc.get(key, 0.0) + w
    total = sum(acc.values())
    if total <= 0:
      return None
    top = None
    for key, share in acc.items():
      w = share / total
      if w < 0.05:
        continue
      b = dict(self.bins.get(key, {"ratio": 1.0, "n": 0}))
      fine = b["n"] >= FULL_COUNT
      a = (FINE_ALPHA if fine else ALPHA) * w
      b["ratio"] = round(b["ratio"] + a * (ratio - b["ratio"]), 4)
      b["n"] = round(b["n"] + w, 3)
      if fine and w >= 0.5:
        b["fine"] = b.get("fine", 0) + 1
        b["pass_since"] = 0
      self.bins[key] = b
      if top is None or w > top[1]:
        top = (key, w)
    self._dirty = True
    return top[0] if top else None

  def _learn_lead(self, t, model, actual):
    """운전자가 모델보다 앞서 움직였는지: actual(t) ≈ model(t+τ) 가 가장 잘 맞는 τ."""
    span = t[-1] - t[0]
    if span < HOLD + LEAD_MAX or np.ptp(model) < 0.3 * MIN_CURV:
      return  # 곡률이 거의 안 변하면(커브 한가운데) 타이밍을 알 수 없음
    errs = []
    for tau in LEAD_STEPS:
      ok = t + tau <= t[-1]
      ahead = np.interp(t[ok] + tau, t, model)
      errs.append(float(np.mean((actual[ok] - ahead) ** 2)))
    best = int(np.argmin(errs))
    if best > 0 and errs[best] > errs[0] * (1.0 - LEAD_GAIN):
      best = 0
    self.lead["sec"] = round(self.lead["sec"] + LEAD_ALPHA * (LEAD_STEPS[best] - self.lead["sec"]), 3)
    self.lead["n"] = round(self.lead["n"] + 1.0, 3)


def curvature_ahead(velocity, yaw_rate, t_idxs, tau: float) -> float:
  """모델 경로에서 τ초 뒤 곡률(요레이트/속도). 자료가 없으면 0."""
  if len(velocity) == 0 or len(velocity) != len(yaw_rate) or len(velocity) != len(t_idxs):
    return 0.0
  v = float(np.interp(tau, t_idxs, velocity))
  yr = float(np.interp(tau, t_idxs, yaw_rate))
  return yr / max(v, 1.0)


def status(b: dict) -> str:
  n = int(b["n"])
  if b["n"] < FULL_COUNT:
    return f"{max(FULL_COUNT - n, 1)}번 더 배우면 완전 적용"
  fine, since = b.get("fine", 0), b.get("pass_since", 0)
  if fine and since < STABLE_PASSES:
    return f"{fine}회 세밀 보정 중" + (f" · 보정 뒤 {since}번 통과" if since else "")
  if since >= STABLE_PASSES or b.get("pass", 0) >= STABLE_PASSES:
    return f"안정 · 검증 {b.get('pass', 0)}번 통과" + (f" (세밀 보정 {fine}회)" if fine else "")
  return f"완전 적용 · 검증 중 ({b.get('pass', 0)}/{STABLE_PASSES})"


def describe(bins: dict) -> list[dict]:
  """관리 화면용: 마디마다 사람이 읽을 수 있는 설명. 아주 조금(0.5회 미만) 배운 마디는 숨긴다."""
  names = ["완만한", "보통", "조금 급한", "급한", "아주 급한", "헤어핀"]
  out = []
  for key in sorted(bins):
    b = bins[key]
    if not isinstance(b, dict) or "ratio" not in b or b["n"] < 0.5:
      continue
    side = "왼쪽" if key[0] == "L" else "오른쪽"
    ci, si = int(key[1]), int(key.split("s")[1])
    out.append({"key": key, "label": f"{side} {names[min(ci, len(names) - 1)]} 커브 · {'빠를 때' if si else '느릴 때'}",
                "percent": round(_knot_scale(b) * 100), "samples": int(round(b["n"])), "fine": b.get("fine", 0),
                "passes": b.get("pass", 0), "pass_since": b.get("pass_since", 0), "status": status(b)})
  return out
