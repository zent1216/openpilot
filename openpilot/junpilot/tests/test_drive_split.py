"""큰 로그를 9MB 조각으로 나눠 올리고, 이어 붙이면 원본과 같은지 (분석 도구가 10MB 넘는 파일을 못 받음)."""
import json
import os

from openpilot.junpilot import drive, gdrive


def test_split_plan_sizes():
  assert drive.split_plan("a", 100, 40) == [("a.part00", 0, 40), ("a.part01", 40, 40), ("a.part02", 80, 20)]
  assert drive.split_plan("b", 40, 40) == [("b", 0, 40)]
  assert drive.split_plan("c", 0, 40) == [("c", 0, 0)]


def test_upload_splits_big_file_and_rejoins(tmp_path, monkeypatch):
  big = tmp_path / "rlog.zst"
  data = os.urandom(drive.PART_SIZE * 2 + 12345)
  big.write_bytes(data)
  small = tmp_path / "qlog.zst"
  small.write_bytes(b"q" * 1000)
  got = {}
  monkeypatch.setattr(gdrive, "folder", lambda name, parent=None: {"id": name, "webViewLink": "x"})

  def fake_upload(name, parent, size, chunks, on_bytes=lambda n: None):
    b = b"".join(chunks)
    assert len(b) == size and size <= drive.PART_SIZE + 10_000
    got[name] = b
    return {"id": name}
  monkeypatch.setattr(gdrive, "upload", fake_upload)
  job = drive.UploadJob("bundle", [("001_rlog.zst", str(big)), ("001_qlog.zst", str(small))], {"route": "r"})
  job._run_gdrive()
  parts = sorted(k for k in got if k.startswith("001_rlog.zst.part"))
  assert len(parts) == 3 and "001_rlog.zst" not in got
  assert b"".join(got[k] for k in parts) == data
  assert got["001_qlog.zst"] == b"q" * 1000
  meta = json.loads(got["meta.json"])
  assert meta["parts"]["001_rlog.zst"]["parts"] == parts
