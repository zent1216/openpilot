import json
import os

from openpilot.junpilot.cutin_near import MIN_ACCEL, NearCutIn

FIX = os.path.join(os.path.dirname(__file__), "fixtures", "near_cutin_1222.json")
DT = 0.05


def run(rows):
  n = NearCutIn()
  return [n.update(DT, *r) for r in rows]


def test_real_logs():
  """실제 로그: 들어온 차에는 감속, 옆에 있기만 했거나 앞질러 간 차에는 아무것도 하지 않음."""
  for ev in json.load(open(FIX))["events"]:
    caps = [c for c in run(ev["rows"]) if c is not None]
    assert bool(caps) == ev["entered"], ev["name"]
    if caps:
      assert min(caps) >= MIN_ACCEL


def test_suv_1222_slows_before_driver_brake():
  ev = [e for e in json.load(open(FIX))["events"] if e["name"] == "SUV"][0]
  caps = run(ev["rows"])
  first = next(i for i, c in enumerate(caps) if c is not None)
  assert first * DT < ev["brake_t"] - 0.4
  assert min(c for c in caps if c is not None) < -0.4


def test_alongside_or_passing_ignored():
  assert not any(c is not None for c in run([(15.0, 15.0, 2.8, 2.0)] * 60))          # 12/13 나란히 있는 차
  assert not any(c is not None for c in run([(12.0, 17.5, 6.0, 1.2)] * 60))          # 훨씬 빠른 차
  assert not any(c is not None for c in run([(12.0, 12.0, 12.0, 1.2)] * 60))         # 8m 밖은 radard가 처리
  n = NearCutIn()
  assert all(n.update(DT, 10.0, 9.0, 4.0, 1.2, enabled=False) is None for _ in range(40))  # 끔


def test_bounded_smooth_and_releases():
  n = NearCutIn()
  prev, caps = 0.0, []
  for _ in range(60):
    c = n.update(DT, 14.0, 6.0, 3.0, -1.2)
    assert MIN_ACCEL <= c <= 0.0 and prev - c <= 2.5 * DT + 1e-6
    prev = c
    caps.append(c)
  assert caps[-1] == MIN_ACCEL
  rel = [n.update(DT, 14.0, 0.0, 0.0, 0.0) for _ in range(60)]
  assert rel[-1] is None and rel[2] is not None


def test_new_car_does_not_inherit_old_position():
  n = NearCutIn()
  for _ in range(10):
    n.update(DT, 10.0, 9.0, 4.0, 2.2)
  for _ in range(10):
    n.update(DT, 10.0, 0.0, 0.0, 0.0)
  assert all(n.update(DT, 10.0, 9.0, 4.0, 1.8) is None for _ in range(20))


def test_bad_values():
  assert NearCutIn().update(DT, float("nan"), 9.0, 4.0, 1.0) is None
