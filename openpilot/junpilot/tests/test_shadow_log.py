import json

from openpilot.junpilot import shadow_log
from openpilot.junpilot.shadow_log import FIELDS, ShadowLog


def test_writes_header_and_rows(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  sl = ShadowLog(lambda: "000000c5--8cd1d69d22")
  for i in range(30):
    sl.update(i * 0.05, {"v": 20.0 + i, "lat": 1, "lat_deg": 37.5012345, "lead": 1, "d_rel": 30.5})
  sl.flush()
  lines = (tmp_path / "shadow" / "000000c5--8cd1d69d22.jsonl").read_text().splitlines()
  head = json.loads(lines[0])
  assert head["fields"] == FIELDS
  rows = [json.loads(x) for x in lines[1:]]
  assert 13 <= len(rows) <= 16  # 0.1초 간격으로만 남김
  assert all(len(r) == len(FIELDS) for r in rows)
  assert rows[0][FIELDS.index("lat_deg")] == 37.501235
  assert rows[0][FIELDS.index("lat")] == 1 and rows[0][FIELDS.index("d_rel")] == 30.5


def test_route_change_starts_new_file(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  r = {"v": "a--1"}
  sl = ShadowLog(lambda: r["v"])
  sl.update(0.0, {"v": 10.0}); r["v"] = "b--2"; sl.update(1.0, {"v": 11.0}); sl.flush()
  names = sorted(p.name for p in (tmp_path / "shadow").iterdir())
  assert names == ["a--1.jsonl", "b--2.jsonl"]


def test_prune_removes_oldest(tmp_path, monkeypatch):
  import os
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  d = shadow_log.shadow_dir()
  for i in range(3):
    p = os.path.join(d, f"r{i}.jsonl")
    open(p, "w").write("x" * 1000)
    os.utime(p, (i, i))
  shadow_log.prune(limit=2500)
  assert sorted(os.listdir(d)) == ["r1.jsonl", "r2.jsonl"]
