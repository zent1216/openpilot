import os
import urllib.error

import pytest

from openpilot.junpilot import nas_sync, shadow_log

URL = "https://example.ts.net/ingest/abc"


def _file(tmp_path, name="r1--0", age=500, size=400):
  p = os.path.join(shadow_log.shadow_dir(), f"{name}.jsonl")
  open(p, "w").write("x" * size)
  t = os.path.getmtime(p) - age
  os.utime(p, (t, t))
  return p


def test_set_config_validates(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  with pytest.raises(ValueError):
    nas_sync.set_config("https://example.com/other")
  nas_sync.set_config(URL + "/")
  assert nas_sync.get_config()["url"] == URL
  assert nas_sync.public_status()["host"] == "example.ts.net"
  assert "abc" not in str(nas_sync.public_status())  # 토큰은 상태에 드러나지 않음


def test_sends_idle_files_once(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  nas_sync.set_config(URL)
  _file(tmp_path, "done--0", age=500)
  _file(tmp_path, "now--1", age=10)       # 아직 기록 중 → 안 보냄
  calls = []
  assert nas_sync.sync_once(post=lambda u, b: calls.append(u)) == 1
  assert calls == [URL + "/done--0"]
  assert nas_sync.sync_once(post=lambda u, b: calls.append(u)) == 0   # 같은 내용은 다시 안 보냄


def test_failure_retries_later(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  nas_sync.set_config(URL)
  _file(tmp_path)

  def boom(u, b):
    raise urllib.error.URLError("secret-host-down")
  assert nas_sync.sync_once(post=boom) == 0
  st = nas_sync.public_status()
  assert st["last_error"] == "URLError" and "secret" not in st["last_error"]
  assert nas_sync.sync_once(post=lambda u, b: {}) == 1
