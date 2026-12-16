import os

from openpilot.junpilot import drive_style as ds_mod
from openpilot.junpilot.drive_style import DriveStyle


def _ds(tmp_path):
  return DriveStyle(path=str(tmp_path / "s.json"))


def _curve(ds, t, lat, secs=3.0, v=20.0):
  k = lat / (v * v)
  n = int(secs * 100)
  for i in range(n):
    ds.update(t + i * 0.01, v, 0.0, 0.0, True, False, False, False, False, 0.0, 0.0, curvature=k)
  ds.update(t + n * 0.01, v, 0.0, 0.0, True, False, False, False, False, 0.0, 0.0, curvature=0.0)
  return t + n * 0.01 + 1.0


def test_curve_learned_and_clipped(tmp_path):
  ds = _ds(tmp_path)
  t = 0.0
  for lat in (1.9, 2.0, 2.1, 2.0, 1.8, 2.2):
    t = _curve(ds, t, lat)
  v = ds.lat_limit()
  assert v is not None and 1.6 <= v <= 2.8


def test_gentle_bends_not_recorded(tmp_path):
  ds = _ds(tmp_path)
  t = 0.0
  for _ in range(10):
    t = _curve(ds, t, 0.9)
  assert ds.data["lat"] == [] and ds.lat_limit() is None


def test_not_learning_while_cruise_on(tmp_path):
  ds = _ds(tmp_path)
  for i in range(500):
    ds.update(i * 0.01, 20.0, 0.0, 0.0, False, False, False, False, True, 30.0, 0.0, curvature=0.01)
  assert ds.data["lat"] == [] and ds.data["gap"] == []


def test_gap_level_from_following_time(tmp_path):
  ds = _ds(tmp_path)
  t = 0.0
  for _ in range(9):
    for i in range(700):  # 7초, 시간간격 1.45초
      ds.update(t + i * 0.01, 20.0, 0.0, 0.0, True, False, False, False, True, 29.0, 0.0)
    ds.update(t + 7.1, 20.0, 0.0, 0.0, True, False, False, False, False, 0.0, 0.0)
    t += 8.0
  assert ds.gap_level() == 3


def test_apply_only_when_stopped_and_rate_limited(tmp_path, monkeypatch):
  ds = _ds(tmp_path)
  ds.data["gap"] = [1.9] * 10
  ds.data["launch"] = [1.8] * 8
  got = {}
  monkeypatch.setattr(ds_mod.store, "get_settings", lambda: {"long_gap": 4, "long_accel": 1})
  monkeypatch.setattr(ds_mod.store, "set_settings", lambda c: got.update(c))
  assert ds.maybe_apply(1000.0, 5.0) == {}          # 달리는 중엔 안 바꿈
  assert ds.maybe_apply(1000.0, 0.0) == {"long_accel": 2}
  assert got == {"long_accel": 2}
  assert ds.maybe_apply(1001.0, 0.0) == {}          # 10분 안에는 다시 안 바꿈


def test_reset_and_describe(tmp_path):
  ds = _ds(tmp_path)
  ds.data["lat"] = [2.0] * 7
  ds.save()
  assert os.path.exists(ds.path)
  ds.reset()
  assert ds.data["lat"] == []
