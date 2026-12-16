from openpilot.junpilot import subtitles


def test_line_and_srt():
  r = {"t": 61.0, "wall": 1795741200.0, "v": 62.4, "set": 75.0, "cruise": True, "lat": True, "en": True, "cut": 48.0}
  assert subtitles.line(r) == "10:00:00 · 62km/h · 크루즈 75 · 조향 중 · 끼어들기 48km/h"
  r2 = {**r, "cruise": False, "lat": False, "en": False, "cut": 0.0, "v": -0.2, "wall": None}
  assert subtitles.line(r2) == "--:--:-- · 0km/h · 크루즈 꺼짐 · 오파 꺼짐"
  srt = subtitles.make_srt([r])
  assert srt.startswith("1\n00:01:01,000 --> 00:01:02,000\n10:00:00")


def test_missing_qlog(tmp_path):
  (tmp_path / "qcamera.ts").write_bytes(b"")
  assert subtitles.for_video(str(tmp_path / "qcamera.ts"), str(tmp_path / "out")) is None


def test_long_mode_line_shows_op_cruise():
  r = {"wall": None, "v": 60.0, "set": 0.0, "cruise": False, "lat": True, "en": True, "cut": 0.0, "long": True, "vcruise": 80.0}
  assert "롱컨 80" in subtitles.line(r) and "크루즈 꺼짐" not in subtitles.line(r)
