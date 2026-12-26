"""정지선 앞에 서기: 모델이 멈추려 할 때만, 더 줄이는 쪽으로만, 정한 크기 안에서."""
import math
import random

from openpilot.junpilot.stop_finish import A_MIN, EXTRA_MAX, StopFinish

DT = 0.05


def arm(sf, v=10.0, stop_d=40.0):
  for _ in range(20):
    sf.update(DT, v, -1.0, -1.0, stop_d, False, 0.0, True)


def drive(use, v=8.0, dist=20.0):
  """모델이 끝에서 감속을 풀어 버리는 경우 (12/27 01:49와 같은 모양). (움직인 거리, 걸린 시간)"""
  sf, x, t = StopFinish(), 0.0, 0.0
  arm(sf, v, dist)
  while v > 0.02 and t < 60:
    a = -1.6 if v > 1.2 else -0.05
    v = max(v + DT * sf.update(DT, v, a, a, max(dist - x, 0.0), False, 0.0, use), 0.0)
    x += v * DT
    t += DT
  return x, t


def test_stops_without_crawling():
  x0, t0 = drive(False)
  x1, t1 = drive(True)
  assert x0 - x1 > 3.0 and t1 < 8.0 < t0


def test_never_accelerates_and_stays_in_limits():
  rng, sf, prev = random.Random(1), StopFinish(), 0.0
  for _ in range(20000):
    v, a = rng.uniform(0, 20), rng.uniform(-3.5, 2)
    m = rng.uniform(-3, 1)
    out = sf.update(DT, v, a, m, rng.choice([None, rng.uniform(0, 90), math.nan]), rng.random() < .1, rng.uniform(0, 60), True)
    assert out <= a and out >= min(a, A_MIN)
    assert sf.extra <= prev + 0.8 * DT + 1e-9
    prev = sf.extra


def test_approach_extra_is_bounded():
  sf = StopFinish()
  for _ in range(100):
    out = sf.update(DT, 14.0, -0.5, -0.5, 30.0, False, 0.0, True)
  assert abs(out - (-0.5 - EXTRA_MAX)) < 1e-6


def test_off_cases():
  for kw in ({"lead": True, "lead_d": 8.0}, {"enabled": False}, {"a_model": 0.2}):
    sf = StopFinish()
    arm(sf)
    args = {"dt": DT, "v": 1.0, "a_cmd": -0.1, "a_model": -0.1, "stop_d": 1.0, "lead": False, "lead_d": 0.0, "enabled": True, **kw}
    assert sf.update(**args) == -0.1


def test_traffic_creep_is_left_alone():
  sf = StopFinish()   # 달리다 멈추는 중이 아니면(정체에서 살살 가는 중) 손대지 않음
  assert all(sf.update(DT, 1.0, -0.2, -0.4, 2.0, False, 0.0, True) == -0.2 for _ in range(200))


def test_cruising_accel_is_untouched():
  sf = StopFinish()   # 모델이 살짝 음수여도 멈추는 중이 아니면 가속을 끊지 않음 (개발 중 발견)
  assert all(sf.update(DT, 14.0, 0.2, -0.05, None, False, 0.0, True) == 0.2 for _ in range(100))
