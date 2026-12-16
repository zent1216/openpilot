"""쉐도잉 기록(shadow.jsonl)에서 내 운전 습관을 뽑아 후보 프로필을 만든다.

기록은 크루즈·오파가 꺼진 '직접 운전' 구간만 쓴다. 위치(GPS)는 이 단계에서는 쓰지 않는다 (장소별 학습은 다음 단계).
"""
import json
from collections import defaultdict

import numpy as np

from .bounds import BOUNDS, SPEED_BINS, clip

KPH = 3.6


def load(path: str) -> dict[str, np.ndarray]:
  with open(path) as f:
    head = json.loads(f.readline())
    rows = [json.loads(x) for x in f if x.strip()]
  arr = np.array([r for r in rows if len(r) == len(head["fields"])], dtype=float).reshape(-1, len(head["fields"]))
  return {k: arr[:, i] for i, k in enumerate(head["fields"])} | {"_period": np.full(len(arr), head["period"])}


def concat(many: list[dict[str, np.ndarray]]) -> dict[str, np.ndarray]:
  return {k: np.concatenate([m[k] for m in many]) for k in many[0]}


def manual_mask(d) -> np.ndarray:
  return (d["lat"] == 0) & (d["long"] == 0) & (d["cruise"] == 0) & (d["blinker"] == 0) & (d["steer_pressed"] >= 0)


def _runs(mask: np.ndarray, t: np.ndarray, max_gap: float = 0.35):
  """연속으로 이어진 구간(시각이 끊기지 않은) 인덱스 범위."""
  out, start = [], None
  for i in range(len(mask)):
    ok = mask[i] and (i == 0 or t[i] - t[i - 1] <= max_gap)
    if mask[i] and start is None:
      start = i
    elif start is not None and (not mask[i] or not ok):
      out.append((start, i)); start = i if mask[i] else None
  if start is not None:
    out.append((start, len(mask)))
  return out


def steer_by_speed(d, m) -> dict:
  """속도 구간별로 '내가 낸 곡률 ÷ 모델이 하려던 곡률'(배율)과 시점 차이(초)."""
  res = {}
  v = d["v"] * KPH
  for lo, hi in SPEED_BINS:
    sel = m & (v >= lo) & (v < hi) & (np.abs(d["curv_model"]) > 0.002)
    n = int(sel.sum())
    if n < BOUNDS["steer_gain"][3]:
      continue
    a, mo = d["curv"][sel], d["curv_model"][sel]
    gain = float((a * mo).sum() / (mo * mo).sum())
    # 시점: 모델 곡률을 ±1초 어긋나게 해서 내 곡률과 가장 잘 맞는 어긋남을 찾음
    best, best_c = 0, -2.0
    full = m & (v >= lo) & (v < hi)
    for sh in range(-10, 11):
      x = np.roll(d["curv_model"], sh)
      sel2 = full & (np.abs(x) > 0.002)
      if sel2.sum() < 50:
        continue
      c = float(np.corrcoef(d["curv"][sel2], x[sel2])[0, 1])
      if c > best_c:
        best, best_c = sh, c
    lag = best * float(d["_period"][0])  # 양수: 모델 값이 먼저 나오고 내가 그만큼 늦게 따라감
    res[f"{lo}-{hi}"] = {"gain": clip("steer_gain", gain), "lag": clip("steer_lag", lag), "n": n}
  return res


def curve_lat(d, m) -> dict | None:
  """커브를 한 번 지날 때 낸 최대 횡가속도의 80분위."""
  v = d["v"]
  lat = np.abs(v * v * d["curv"])
  sel = m & (v * KPH >= 30) & (lat > 0.7)
  peaks = []
  for a, b in _runs(sel, d["t"]):
    if (b - a) * float(d["_period"][0]) >= 1.5:
      p = float(lat[a:b].max())
      if p >= 1.2:
        peaks.append(p)
  if len(peaks) < BOUNDS["curve_lat"][3]:
    return None
  return {"value": clip("curve_lat", float(np.percentile(peaks, 80))), "n": len(peaks)}


def decel(d, m) -> dict | None:
  sel = m & (d["lead"] == 0) & (d["v"] * KPH >= 30) & (d["a"] < -0.2) & (d["brake"] == 0)
  n = int(sel.sum())
  if n < BOUNDS["decel_pref"][3]:
    return None
  return {"value": clip("decel_pref", float(np.median(-d["a"][sel]))), "n": n}


def gap(d, m) -> dict:
  res = {}
  v = d["v"] * KPH
  for lo, hi in SPEED_BINS:
    sel = m & (d["lead"] == 1) & (v >= lo) & (v < hi) & (np.abs(d["v_rel"]) < 1.0) & (d["brake"] == 0) & (d["d_rel"] > 5)
    n = int(sel.sum())
    if n < BOUNDS["gap_thw"][3]:
      continue
    thw = d["d_rel"][sel] / np.maximum(d["v"][sel], 0.5)
    res[f"{lo}-{hi}"] = {"value": clip("gap_thw", float(np.median(thw))), "n": n}
  return res


def lane_offset(d, m) -> dict | None:
  sel = m & (d["v"] * KPH >= 50) & (np.abs(d["curv"]) < 0.001) & (d["lane_l"] < -0.5) & (d["lane_r"] > 0.5)
  n = int(sel.sum())
  if n < BOUNDS["lane_offset_cm"][3]:
    return None
  c = float(np.median((d["lane_l"][sel] + d["lane_r"][sel]) / 2))  # 차선 가운데가 차의 오른쪽(+)에 있으면 내가 왼쪽에 붙은 것
  return {"value": clip("lane_offset_cm", -c * 100), "n": n}  # 내가 선호하는 위치: 가운데에서 이만큼 오른쪽(+)


def launch(d, m) -> dict | None:
  sel = m & (d["lead"] == 0) & (d["v"] < 8) & (d["v"] > 0.5) & (d["a"] > 0.3)
  n = int(sel.sum())
  if n < BOUNDS["launch_accel"][3]:
    return None
  return {"value": clip("launch_accel", float(np.median(d["a"][sel]))), "n": n}


def analyze(many: list[dict[str, np.ndarray]]) -> dict:
  d = concat(many)
  m = manual_mask(d)
  prof = {"rows": int(len(d["t"])), "manual_rows": int(m.sum()), "steer": steer_by_speed(d, m), "gap": gap(d, m)}
  for k, f in (("curve_lat", curve_lat), ("decel", decel), ("lane_offset", lane_offset), ("launch", launch)):
    r = f(d, m)
    if r is not None:
      prof[k] = r
  return prof


def flatten(prof: dict) -> dict[str, float]:
  """승인 비교용 평평한 값: 이름 → 값."""
  out = {}
  for sp, s in prof.get("steer", {}).items():
    out[f"steer_gain/{sp}"] = s["gain"]
    out[f"steer_lag/{sp}"] = s["lag"]
  for sp, g in prof.get("gap", {}).items():
    out[f"gap_thw/{sp}"] = g["value"]
  for k, name in (("curve_lat", "curve_lat"), ("decel", "decel_pref"), ("lane_offset", "lane_offset_cm"), ("launch", "launch_accel")):
    if k in prof:
      out[name] = prof[k]["value"]
  return out


def tol_of(name: str) -> float:
  return BOUNDS[name.split("/")[0]][2]


def group_counts(prof: dict) -> dict[str, int]:
  c = defaultdict(int)
  for k in flatten(prof):
    c[k.split("/")[0]] += 1
  return dict(c)
