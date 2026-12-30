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


def test_issue_list_goes_with_drive_logs(tmp_path, monkeypatch):
  import json

  from openpilot.junpilot import store
  from openpilot.junpilot.issues import IssueLog
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  nas_sync.set_config(URL)
  log = IssueLog()
  log.add("mark", 10.0, {"note": "왼쪽으로 붙음"})
  log.flush(0.0, force=True)
  p = os.path.join(store.data_dir(), "issues.json")
  sent = []

  def post(u, b):
    sent.append((u, b))
  assert nas_sync.sync_once(post=post) == 0            # 방금 바뀜 (주행 중일 수 있음)
  t = os.path.getmtime(p)
  assert nas_sync.sync_once(now=t + 6, post=post, off=False) == 1   # 달리는 중에도 바로
  assert nas_sync.sync_once(now=t + 500, post=post) == 0            # 같은 내용은 다시 안 보냄
  log.add("mark", 12.0, {})
  log.flush(0.0, force=True)
  os.utime(p, (t + 10, t + 10))
  assert nas_sync.sync_once(now=t + 20, post=post, off=False) == 0  # 달리는 중엔 1분에 한 번까지
  assert nas_sync.sync_once(now=t + 20, post=post, off=True) == 1   # 시동을 끄면 바로
  url, body = sent[0]
  head = json.loads(body)
  assert url == URL + "/issues" and head["fields"] == shadow_log.FIELDS and body.count(b"\n") == 1
  assert "왼쪽으로 붙음" in head["text"][1] and head["issues"][0]["type"] == "mark"
  assert head["settings"]["center_learn"] is True
  assert "ingest" not in body.decode() and "example" not in body.decode()   # 주소·토큰은 싣지 않음


def test_broken_issue_list_does_not_block_drive_logs(tmp_path, monkeypatch):
  from openpilot.junpilot import store
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  nas_sync.set_config(URL)
  _file(tmp_path)
  store.save("issues.json", {"items": []})
  p = os.path.join(store.data_dir(), "issues.json")
  os.utime(p, (1, 1))
  monkeypatch.setattr(nas_sync, "notes_body", lambda v="": 1 / 0)
  assert nas_sync.sync_once(post=lambda u, b: {}) == 1
  assert nas_sync.public_status()["last_error"] == "ZeroDivisionError"


def test_drive_log_goes_right_after_ignition_off(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  nas_sync.set_config(URL)
  _file(tmp_path, "end--0", age=10)
  assert nas_sync.sync_once(post=lambda u, b: {}, off=False) == 0
  assert nas_sync.sync_once(post=lambda u, b: {}, off=True) == 1


def test_ignition_state_uses_existing_param(monkeypatch):
  import re
  import sys
  from pathlib import Path
  from types import SimpleNamespace as NS
  src = Path(nas_sync.__file__).read_text()
  keys = (Path(nas_sync.__file__).parents[1] / "common/params_keys.h").read_text()
  for k in re.findall(r'(?:get_bool|p\.get)\("(\w+)"\)', src):
    assert f'"{k}"' in keys, k
  for off in (True, False):
    monkeypatch.setitem(sys.modules, "openpilot.common.params", NS(Params=lambda off=off: NS(get_bool=lambda k: off)))
    assert nas_sync._off() is off
