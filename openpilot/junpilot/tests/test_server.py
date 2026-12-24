import base64
import json
import os
import threading
import time
from http.server import ThreadingHTTPServer

import pytest
import requests

from openpilot.junpilot import drive, store
from openpilot.junpilot.web import server


class FakeDevice:
  def __init__(self, log_root):
    self.params = {"IsLdwEnabled": False, "IsMetric": True, "LanguageSetting": "en", "OpenpilotEnabledToggle": True,
                   "DisengageOnAccelerator": False, "AlwaysOnDM": False, "RecordFront": False, "RecordAudio": False}
    self.onroad = False
    self.root = log_root
    self.alert = None
    self.rebooted = False

  def get_param(self, k): return self.params.get(k)
  def put_param(self, k, v): self.params[k] = v
  def is_onroad(self): return self.onroad
  def info(self): return {"Version": "0.11", "GitBranch": "junpilot", "GitCommit": "abc", "car": None}
  def log_root(self): return self.root
  def ip_addresses(self): return ["192.168.43.1"]
  def set_pairing_alert(self, show, text=""): self.alert = text if show else None
  def check_update(self, download=False):
    self.update_req = "download" if download else "check"
    return True

  def branch_state(self):
    from openpilot.junpilot.device import BRANCHES
    cur = self.params.get("GitBranch", "junpilot")
    return {"current": cur, "target": self.params.get("UpdaterTargetBranch") or cur,
            "choices": [{"id": k, "name": v} for k, v in BRANCHES.items()]}

  def set_branch(self, b):
    from openpilot.junpilot.device import BRANCHES
    if b not in BRANCHES:
      raise ValueError("고를 수 없는 판이에요.")
    self.params["UpdaterTargetBranch"] = b
    return self.check_update(download=True)
  def reboot(self): self.rebooted = True
  def reset_calibration(self): self.calib_reset = True


@pytest.fixture
def env(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path / "jp"))
  logs = tmp_path / "realdata"
  for seg in range(2):
    d = logs / f"0000001c--4e7a1b2c3d--{seg}"
    d.mkdir(parents=True)
    (d / "qlog.zst").write_bytes(os.urandom(1000 + seg))
    (d / "rlog.zst").write_bytes(os.urandom(20_000))
  dev = FakeDevice(str(logs))
  app = server.App(dev)
  httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(app))
  threading.Thread(target=httpd.serve_forever, daemon=True).start()
  base = f"http://127.0.0.1:{httpd.server_address[1]}"
  yield app, dev, base
  httpd.shutdown()


def paired(app, base):
  s = requests.Session()
  r = s.post(base + "/api/pair", json={"code": app.code, "name": "폰"})
  assert r.status_code == 200, r.text
  return s


def test_index_and_ping(env):
  app, dev, base = env
  assert "준파일럿" in requests.get(base + "/").text
  assert requests.get(base + "/api/ping").json() == {"paired": False, "pairing": True}


def test_requires_pairing(env):
  app, dev, base = env
  assert requests.get(base + "/api/status").status_code == 401
  assert requests.post(base + "/api/settings", json={}).status_code == 401


def test_pairing_flow_and_lockout(env):
  app, dev, base = env
  app.update_alert()
  assert app.code in dev.alert and dev.alert.isascii()
  wrong = "000000" if app.code != "000000" else "111111"
  for _ in range(server.MAX_FAILS):
    assert requests.post(base + "/api/pair", json={"code": wrong}).status_code == 403
  # 잠금 중에는 맞는 코드도 거부
  assert requests.post(base + "/api/pair", json={"code": app.code}).status_code == 403
  app.locked_until = 0
  s = paired(app, base)
  assert s.get(base + "/api/ping").json()["paired"] is True
  assert s.get(base + "/api/status").status_code == 200
  # 코드는 한 번 쓰면 닫힘
  assert requests.post(base + "/api/pair", json={"code": app.code}).status_code == 403
  app.update_alert()
  assert dev.alert is None


def test_no_pairing_while_onroad(env):
  app, dev, base = env
  dev.onroad = True
  assert requests.post(base + "/api/pair", json={"code": app.code}).status_code == 403


def test_settings(env):
  app, dev, base = env
  s = paired(app, base)
  st = s.get(base + "/api/settings").json()
  assert "IsLdwEnabled" in st["official"] and "cruise_style" in st["junpilot"]
  r = s.post(base + "/api/settings", json={"official": {"IsLdwEnabled": True, "LanguageSetting": "ko"}, "junpilot": {"follow_gap": 2}})
  assert r.status_code == 200, r.text
  assert dev.params["IsLdwEnabled"] is True and dev.params["LanguageSetting"] == "ko"
  assert store.get_settings()["follow_gap"] == 2
  # 잘못된 값, 목록 밖 항목은 거부하고 아무것도 바꾸지 않음
  assert s.post(base + "/api/settings", json={"official": {"IsMetric": False}, "junpilot": {"follow_gap": 9}}).status_code == 400
  assert dev.params["IsMetric"] is True
  assert s.post(base + "/api/settings", json={"official": {"DongleId": "x"}}).status_code == 400
  # 주행 중 변경 금지
  dev.onroad = True
  assert s.post(base + "/api/settings", json={"official": {"IsLdwEnabled": False}}).status_code == 403
  assert dev.params["IsLdwEnabled"] is True
  assert s.get(base + "/api/settings").json()["onroad"] is True
  # 시동은 켜져 있어도 P·N단에 멈춰 있으면 변경 가능

  class Parked:
    def is_parked(self):
      return True
  app.collector = Parked()
  assert s.get(base + "/api/settings").json()["onroad"] is False
  assert s.post(base + "/api/settings", json={"official": {"IsLdwEnabled": False}}).status_code == 200
  assert dev.params["IsLdwEnabled"] is False
  app.collector = None


def test_routes_and_download(env):
  app, dev, base = env
  s = paired(app, base)
  routes = s.get(base + "/api/routes").json()["routes"]
  assert len(routes) == 1 and routes[0]["segments"] == [0, 1] and routes[0]["kinds"] == ["qlog", "rlog"]
  r = s.get(base + "/api/download/0000001c--4e7a1b2c3d/1/qlog")
  assert r.status_code == 200 and len(r.content) == 1001
  r = s.get(base + "/api/download/0000001c--4e7a1b2c3d/0/rlog")
  assert r.status_code == 200 and r.headers["Content-Disposition"].startswith("attachment")
  assert s.get(base + "/api/download/..%2f..%2fetc/0/qlog").status_code in (400, 404)
  # 한 주행 전체를 zip 하나로
  import io
  import zipfile
  r = s.get(base + "/api/download_all/0000001c--4e7a1b2c3d/qlog")
  assert r.status_code == 200 and r.headers["Content-Type"] == "application/zip"
  z = zipfile.ZipFile(io.BytesIO(r.content))
  assert sorted(z.namelist()) == ["000_qlog.zst", "001_qlog.zst"] and len(z.read("001_qlog.zst")) == 1001


def test_send_to_drive(env, monkeypatch):
  app, dev, base = env
  s = paired(app, base)
  received = {}

  def fake_post(url, payload, timeout=120):
    assert payload["secret"] == "s3cret"
    received.setdefault(payload["name"], {})[payload["part"]] = base64.b64decode(payload["data"])

  monkeypatch.setattr(drive, "CHUNK", 7000)
  orig = drive.UploadJob.__init__
  monkeypatch.setattr(drive.UploadJob, "__init__", lambda self, *a, **k: orig(self, *a, post=fake_post))
  # 설정 전에는 실패
  assert s.post(base + "/api/drive", json={"url": "http://evil.com", "secret": "x"}).status_code == 400
  assert s.post(base + "/api/drive", json={"url": "https://script.google.com/macros/s/x/exec", "secret": "s3cret"}).status_code == 200
  r = s.post(base + "/api/send", json={"route": "0000001c--4e7a1b2c3d", "kinds": ["qlog", "rlog"], "note": "커브 흔들림"})
  assert r.status_code == 200, r.text
  for _ in range(50):
    job = s.get(base + "/api/job").json()["job"]
    if job["state"] in ("완료", "실패"):
      break
    time.sleep(0.05)
  assert job["state"] == "완료", job
  assert set(received) == {"meta.json", "000_qlog.zst", "000_rlog.zst", "001_qlog.zst", "001_rlog.zst"}
  rlog = b"".join(received["000_rlog.zst"][i] for i in sorted(received["000_rlog.zst"]))
  assert rlog == open(os.path.join(dev.root, "0000001c--4e7a1b2c3d--0", "rlog.zst"), "rb").read()
  assert len(received["000_rlog.zst"]) == 3  # 20000바이트 / 7000 = 3조각
  meta = json.loads(received["meta.json"][0])
  assert meta["note"] == "커브 흔들림" and meta["device"]["GitBranch"] == "junpilot"


def test_rejects_non_lan_clients():
  assert server._private("192.168.43.20") and server._private("10.0.0.3") and server._private("127.0.0.1")
  assert not server._private("8.8.8.8")
  assert not server._private("100.64.1.1")  # 통신사(LTE) 공유 주소 차단
  assert not server._private("211.234.10.5")


def test_app_download(env, tmp_path, monkeypatch):
  app, dev, base = env
  appdir = tmp_path / "appdir"
  appdir.mkdir()
  monkeypatch.setattr(server, "APP_DIR", str(appdir))
  assert requests.get(base + "/api/app/version").json()["versionCode"] == 0
  assert requests.get(base + "/app/junpilot.apk").status_code == 404
  (appdir / "junpilot.apk").write_bytes(b"PK-apk")
  (appdir / "version.json").write_text('{"versionCode": 3, "versionName": "1.0.3"}')
  assert requests.get(base + "/api/app/version").json()["versionCode"] == 3
  r = requests.get(base + "/app/junpilot.apk")
  assert r.content == b"PK-apk" and r.headers["Content-Type"] == "application/vnd.android.package-archive"


def test_unexpected_error_returns_message(env, monkeypatch):
  app, dev, base = env

  def boom(*a, **k):
    raise TypeError("알림 저장 실패")
  monkeypatch.setattr(dev, "set_pairing_alert", boom)
  app._last_alert = None
  r = requests.post(base + "/api/show_code", json={})
  assert r.status_code == 500 and "TypeError" in r.json()["error"]
  monkeypatch.setattr(dev, "is_onroad", boom)
  r = requests.get(base + "/api/ping")
  assert r.status_code == 500 and "알림 저장 실패" in r.json()["error"]


def test_trusted_code_works_while_onroad(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  from openpilot.junpilot.web.server import App

  class Dev:
    onroad = True
    def is_onroad(self):
      return self.onroad
    def set_pairing_alert(self, *a, **k):
      pass
    def ip_addresses(self):
      return []

  app = App(Dev())
  assert not app.pairing_active()  # 장치 화면 코드는 주행 중 막힘
  code = app.new_trusted_code()
  assert app.pairing_active()
  assert app.pair(code, "폰")
  assert not app.pairing_active()  # 한 번 쓰면 닫힘


def test_ai_summary_and_reset(env):
  app, dev, base = env
  s = paired(app, base)
  d = s.get(base + "/api/ai").json()
  assert d["curve"]["total"] == 0 and d["cruise"]["total"] == 0 and d["cruise"]["empty"]
  assert s.post(base + "/api/curve_learn/reset", json={}).status_code == 200
  assert s.post(base + "/api/cruise_learn/reset", json={}).status_code == 200


def test_dev_mode_toggle(env):
  app, dev, base = env
  s = paired(app, base)
  assert s.get(base + "/api/status").json()["dev_mode"] is False
  assert s.post(base + "/api/dev_mode", json={"on": True}).json()["dev_mode"] is True
  assert s.get(base + "/api/status").json()["dev_mode"] is True
  s.post(base + "/api/dev_mode", json={"on": False})
  assert s.get(base + "/api/status").json()["dev_mode"] is False


def test_reboot_and_calibration_reset(env):
  app, dev, base = env
  s = paired(app, base)
  assert s.post(base + "/api/calibration/reset", json={}).status_code == 200
  assert getattr(dev, "calib_reset", False)
  assert s.post(base + "/api/reboot", json={}).status_code == 200 and dev.rebooted
  # 주행 중(P·N 아님)에는 막힘
  dev.onroad = True
  dev.calib_reset = False
  r = s.post(base + "/api/calibration/reset", json={})
  assert r.status_code == 403 and not dev.calib_reset
  assert s.post(base + "/api/reboot", json={}).status_code == 403
  assert s.post(base + "/api/update/download", json={}).status_code == 403
  # 시동 켜져 있어도(유틸리티 모드) P단에 멈춰 있으면 재부팅·업데이트 가능

  class Parked:
    def is_parked(self):
      return True
  app.collector = Parked()
  dev.rebooted = False
  assert s.post(base + "/api/reboot", json={}).status_code == 200 and dev.rebooted
  assert s.post(base + "/api/update/download", json={}).status_code == 200
  app.collector = None


def test_display_token_is_events_only(env):
  app, dev, base = env
  s = paired(app, base)
  tok = s.get(base + "/api/display_token").json()["token"]
  assert s.get(base + "/api/display_token").json()["token"] == tok  # 같은 토큰을 다시 줌
  h = {"Authorization": f"Bearer {tok}"}
  # 보조 화면 토큰: 실시간 값만 가능, 설정·상태·쓰기·토큰 발급은 막힘
  assert requests.get(base + "/api/status", headers=h).status_code == 403
  assert requests.get(base + "/api/display_token", headers=h).status_code == 403
  assert requests.post(base + "/api/reboot", json={}, headers=h).status_code == 403
  assert requests.get(base + "/api/events", headers={}).status_code == 401


def test_branch_switch_api(env):
  app, dev, base = env
  s = paired(app, base)
  st = s.get(base + "/api/status").json()
  assert st["branch"]["current"] == "junpilot" and [c["id"] for c in st["branch"]["choices"]] == ["junpilot", "junpilot-next", "junpilot-next-codex"]
  assert s.post(base + "/api/branch", json={"branch": "master"}).status_code == 400
  dev.params["GitBranch"] = "junpilot-next"
  r = s.post(base + "/api/branch", json={"branch": "junpilot-next-codex"})
  assert r.status_code == 200 and r.json()["branch"]["target"] == "junpilot-next-codex"
  assert dev.update_req == "download"
  dev.onroad = True   # 주행 중(P단 아님)에는 막힘
  dev.update_req = None
  assert s.post(base + "/api/branch", json={"branch": "junpilot"}).status_code == 403
  assert dev.update_req is None and dev.params["UpdaterTargetBranch"] == "junpilot-next-codex"


def test_gap_settings_merged_into_one(env):
  """12/17: 차간거리 칸은 '시동 켤 때' 하나만 보이고, 마지막 단계(long_gap)는 숨겨서 저장·시작 단계 계산에만 쓴다."""
  from openpilot.junpilot import long_gap
  app, dev, base = env
  s = paired(app, base)
  st = s.get(base + "/api/settings").json()
  assert "long_gap" not in st["junpilot"]
  assert "long_gap_start" in st["junpilot"]
  assert st["junpilot"]["long_gap_start"]["label"] == "롱컨 차간거리 (시동 켤 때)"
  # 핸들 버튼으로 바꾼 마지막 단계는 그대로 저장되고(selfdrived 경로) '그대로 두기'가 그 단계로 시작
  store.set_settings({"long_gap": 2, "long_gap_start": 0})
  assert long_gap.start_gap(store.get_settings()) == 2
  # 고정 단계를 고르면 마지막 단계와 상관없이 그 단계
  assert s.post(base + "/api/settings", json={"junpilot": {"long_gap_start": 3}}).status_code == 200
  assert long_gap.start_gap(store.get_settings()) == 3
  # 숨긴 값도 저장 목록에서 빠지지 않음 (빠지면 버튼으로 바꾼 단계를 잃음)
  assert store.get_settings()["long_gap"] == 2


def test_live_settings_while_driving_and_in_neutral(env):
  """12/21: 주행 중엔 표시·기록·학습만, N단 정차면 가감속 설정도, 조향 보정·오파 기본 설정은 P단에서만."""
  from openpilot.junpilot import live_settings
  app, dev, base = env
  s = paired(app, base)
  dev.onroad = True

  class Col:
    parked = False
    n = False

    def is_parked(self):
      return self.parked

    def is_stopped_n(self):
      return self.n
  col = Col()
  app.collector = col
  try:
    # 달리는 중
    st = s.get(base + "/api/settings").json()
    assert st["level"] == "drive" and st["onroad"] is True  # 예전 앱은 onroad로 전체를 잠그므로 그대로
    assert st["junpilot"]["speed_cal"]["editable"] is True
    assert st["junpilot"]["long_accel"]["editable"] is False and "N단" in st["junpilot"]["long_accel"]["lock_hint"]
    assert st["junpilot"]["curve_steer"]["editable"] is False and "P단" in st["junpilot"]["curve_steer"]["lock_hint"]
    assert st["official"]["IsLdwEnabled"]["editable"] is False
    assert s.post(base + "/api/settings", json={"junpilot": {"speed_cal": 104}}).status_code == 200
    assert store.get_settings()["speed_cal"] == 104
    long_accel = store.get_settings()["long_accel"]
    r = s.post(base + "/api/settings", json={"junpilot": {"long_accel": 2 if long_accel != 2 else 0}})
    assert r.status_code == 403 and store.get_settings()["long_accel"] == long_accel
    # 같은 값을 다시 보내는 건 괜찮음 (관리 페이지·앱이 묶어서 보낼 때)
    assert s.post(base + "/api/settings", json={"junpilot": {"long_accel": long_accel, "speed_cal": 105}}).status_code == 200
    assert s.post(base + "/api/settings", json={"official": {"IsLdwEnabled": not dev.params["IsLdwEnabled"]}}).status_code == 403
    # 금지 항목이 하나라도 섞이면 허용 항목도 안 바뀜
    r = s.post(base + "/api/settings", json={"junpilot": {"speed_cal": 99, "curve_steer": 90}})
    assert r.status_code == 403 and store.get_settings()["speed_cal"] == 105

    # N단 정차
    col.n = True
    st = s.get(base + "/api/settings").json()
    assert st["level"] == "stop"
    assert st["junpilot"]["long_accel"]["editable"] is True and st["junpilot"]["curve_steer"]["editable"] is False
    assert s.post(base + "/api/settings", json={"junpilot": {"long_accel": 2 if long_accel != 2 else 0}}).status_code == 200
    assert s.post(base + "/api/settings", json={"junpilot": {"curve_steer": 90}}).status_code == 403
    assert s.post(base + "/api/settings", json={"junpilot": {"steer_stock": not store.get_settings()["steer_stock"]}}).status_code == 403

    # P단 정차: 전부
    col.n, col.parked = False, True
    st = s.get(base + "/api/settings").json()
    assert st["level"] == "all" and st["onroad"] is False
    assert all(x["editable"] for x in st["junpilot"].values())
    assert s.post(base + "/api/settings", json={"junpilot": {"curve_steer": 90}}).status_code == 200
  finally:
    app.collector = None
  assert live_settings.level(False, False, False) == "all"


def test_live_settings_keys_exist():
  """오타로 없는 설정을 적으면 아무 효과가 없으니 막는다. 조향 보정·감시는 주행 중 목록에 들어가면 안 됨."""
  from openpilot.junpilot import live_settings
  keys = set(store.JUNPILOT_SETTINGS)
  assert live_settings.DRIVE <= keys and live_settings.STOP <= keys
  assert not (live_settings.DRIVE & live_settings.STOP)
  park_only = {"steer_stock", "center_learn", "curve_steer", "steer_timing", "lane_center", "lane_offset",
               "close_lead_center", "op_dm_alerts", "ready_only"}
  assert not (park_only & (live_settings.DRIVE | live_settings.STOP))
