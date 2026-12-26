"""주행 중 전원이 끊긴 뒤: 남은 잠금 파일과 잘린 기록 때문에 전송·변환이 멈추지 않는지."""
import json

import numpy as np

from openpilot.junpilot import ai_archive as arc, ai_transfer as tx, export_features as ex
from openpilot.junpilot.ai_record import RECORD, SCHEMA

ROUTE = "00000114--aaaa"


class Dev:
  def __init__(self, root):
    self.root, self.route = root, ""

  def is_onroad(self):
    return bool(self.route)

  def get_param(self, key):
    return self.route if key == "CurrentRoute" else ""

  def log_root(self):
    return str(self.root)


def setup(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path / "data"))
  arc._locks.clear()
  now = [1000.]
  monkeypatch.setattr(arc.time, "monotonic", lambda: now[0])
  dev = Dev(tmp_path / "log")
  seg = dev.root / f"{ROUTE}--3"
  seg.mkdir(parents=True)
  for f in arc.ROAD:
    (seg / f).write_bytes(b"x" * 100)
  (seg / "rlog.lock").touch()
  return dev, seg, now


def take(t):
  got = []
  while p := t.phone("a", None, 2):
    got.append(p[0].split("/")[1])
    t.phone("a", p[0], 2)
  return got


def test_stale_lock_finishes_after_wait(tmp_path, monkeypatch):
  dev, seg, now = setup(tmp_path, monkeypatch)
  folder = arc.root() / ROUTE
  folder.mkdir()
  (folder / "00003-mark.event").write_text(json.dumps({"segment": 3, "kind": "mark"}))
  t = tx.Transfer(dev)
  t.configure("a", {"mode": "phone", "protocol": 2})
  assert "complete.json" not in take(t)      # 처음엔 아직 쓰는 중일 수 있다고 봄
  now[0] += arc.STALE + 1
  got = take(t)
  assert got[-1] == "complete.json" and "00003_fcamera.hevc.seal" in got


def test_lock_of_current_drive_never_expires(tmp_path, monkeypatch):
  dev, seg, now = setup(tmp_path, monkeypatch)
  dev.route = ROUTE
  for _ in range(5):
    assert arc.recording(dev, seg)
    now[0] += 1000


def test_file_still_growing_keeps_lock(tmp_path, monkeypatch):
  dev, seg, now = setup(tmp_path, monkeypatch)
  for i in range(5):
    assert arc.recording(dev, seg)
    now[0] += arc.STALE + 1
    with (seg / "rlog.zst").open("ab") as f:
      f.write(b"y" * (i + 1))
  assert arc.recording(dev, seg)
  now[0] += arc.STALE + 1
  assert not arc.recording(dev, seg)


def test_torn_last_frame_is_dropped(tmp_path):
  p = tmp_path / "1.jpa"
  rows = np.zeros(5, dtype=RECORD)
  rows["sequence"] = range(5)
  p.write_bytes((json.dumps({"version": 2, "schema": SCHEMA}) + "\n").encode() + rows.tobytes()[:-300])
  _, r = ex.read(p)
  assert list(r["sequence"]) == [0, 1, 2, 3]
