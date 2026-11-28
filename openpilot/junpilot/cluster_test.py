"""준파일럿: 계기판 테스트 — 정차 중 옆 차선 칠하기 신호 값을 3초마다 바꿔 보여줌.

관리 페이지에서 시작하면 /tmp 파일에 시작 시각을 적고, controlsd가 그걸 읽어 지금 번호를 CarControl로 넘긴다.
차가 움직이면(2km/h 이상) 바로 끝낸다.
"""
import json
import os
import time

from opendbc.car.hyundai.hyundaicanfd import CLUSTER_TEST_STEPS

PATH = "/tmp/junpilot_cluster_test.json"
STEP_TIME = 3.0
MOVING = 2 / 3.6
LABELS = {"LANE_LEFT": "왼쪽 차선 칸", "LANE_RIGHT": "오른쪽 차선 칸", "LANE_HIGHLIGHT": "차선 강조"}
_cache = {"t": 0.0, "start": None}


def start():
  with open(PATH, "w") as f:
    json.dump({"start": time.monotonic()}, f)


def stop():
  try:
    os.remove(PATH)
  except OSError:
    pass


def _start_time():
  now = time.monotonic()
  if now - _cache["t"] > 0.5:
    _cache["t"] = now
    try:
      with open(PATH) as f:
        _cache["start"] = float(json.load(f)["start"])
    except (OSError, ValueError, KeyError):
      _cache["start"] = None
  return _cache["start"]


def step_at(start, now) -> int:
  n = int((now - start) / STEP_TIME) + 1
  return n if 0 < n <= len(CLUSTER_TEST_STEPS) else 0


def current_step(v_ego: float) -> int:
  start = _start_time()
  if start is None:
    return 0
  if v_ego > MOVING:
    stop()
    _cache["start"] = None
    return 0
  return step_at(start, time.monotonic())


def status() -> dict:
  try:
    with open(PATH) as f:
      start = float(json.load(f)["start"])
  except (OSError, ValueError, KeyError):
    return {"running": False, "total": len(CLUSTER_TEST_STEPS)}
  n = step_at(start, time.monotonic())
  if n == 0:
    return {"running": False, "done": True, "total": len(CLUSTER_TEST_STEPS)}
  sig, val = CLUSTER_TEST_STEPS[n - 1]
  return {"running": True, "step": n, "total": len(CLUSTER_TEST_STEPS), "label": f"{LABELS[sig]} {val}"}
