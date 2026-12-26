#!/usr/bin/env python3
"""준파일럿 관리 페이지 서버.

- 같은 와이파이/핫스팟의 휴대폰·노트북에서 http://<장치 IP>:8082 로 접속
- 장치 화면에 뜬 6자리 페어링 코드로 한 번 연결하면 이후 자동 접속
- 사설망(192.168.x, 10.x, 172.16~31.x) 주소에서 온 요청만 받는다
"""
import hmac
import ipaddress
import json
import os
import zipfile
import queue
import secrets
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, unquote, parse_qs

from openpilot.junpilot import store, drive, gdrive, tracker, discovery
from openpilot.junpilot import live_settings
from openpilot.junpilot.issues import KEEP_DAYS, IssueLog
from openpilot.junpilot.ai_transfer import Transfer
from openpilot.junpilot.collector import Broadcaster, drives_dir
from openpilot.junpilot.device import OFFICIAL_SETTINGS
from openpilot.junpilot.setting_sections import categories_payload, section_of
from openpilot.junpilot.setting_help import help_for

PORT = int(os.getenv("JUNPILOT_PORT", "8082"))
PAIR_WINDOW = 10 * 60  # 페어링 코드 표시 시간(초)
MAX_FAILS = 5
LOCK_TIME = 60
COOKIE = "junpilot_token"
INDEX_HTML = os.path.join(os.path.dirname(__file__), "index.html")
APP_DIR = os.path.join(os.path.dirname(__file__), "app")  # 휴대폰 앱 APK (junpilot-app 빌드 결과를 함께 배포)


UPDATE_PROGRESS_FILE = "/tmp/junpilot_update_progress.json"  # system/updated/updated.py가 적음


def update_progress() -> dict | None:
  """업데이트 받기·설치 진행률 (최근 2분 안에 갱신된 것만)."""
  try:
    with open(UPDATE_PROGRESS_FILE) as f:
      d = json.load(f)
    if time.time() - float(d.get("t", 0)) > 120:  # noqa: TID251
      return None
    return {"pct": float(d.get("pct", 0)), "stage": str(d.get("stage", ""))}
  except (OSError, ValueError):
    return None

class _StreamWriter:
  """zip을 다 만들지 않고 바로 보내기 위한, 위치만 세는 쓰기 전용 래퍼."""
  def __init__(self, f):
    self.f, self.pos = f, 0

  def write(self, b):
    self.f.write(b)
    self.pos += len(b)
    return len(b)

  def tell(self):
    return self.pos

  def flush(self):
    self.f.flush()

ROUTE_FILES = {"qlog": ("qlog.zst", "qlog"), "rlog": ("rlog.zst", "rlog"), "qcamera": ("qcamera.ts",)}


class App:
  def __init__(self, device, clock=time.monotonic):
    self.dev = device
    self.device_id = discovery.device_id()
    self.clock = clock
    self.lock = threading.Lock()
    self.code = ""
    self.code_until = 0.0
    self.code_trusted = False  # 이미 연결된 기기가 만든 코드면 주행 중에도 연결 가능
    self.fails = 0
    self.locked_until = 0.0
    self.job: drive.UploadJob | None = None
    self.gdrive_login: gdrive.Login | None = None
    self._last_alert: str | None = None
    self.broadcaster = Broadcaster()
    self.collector = None  # 장치에서 main()이 설정
    self.issues = IssueLog()  # 이상 상황 모음 (수집기와 같이 씀)
    self.transfer = Transfer(device)
    self.piece_lock = threading.Lock()
    self.transfer.healthy = lambda: time.monotonic() < getattr(self.collector, "transfer_until", 0)
    self.issues.on_event = self.transfer.archive.mark
    self.nmirror = None  # 장치에서 main()이 설정 (엔미러 연동)
    self.new_code()

  # ---- 이상 상황 ----
  def mark_issue(self, note: str = "") -> dict:
    """'지금 이상해요' 버튼. 그 순간의 속도·앞차도 함께 남기고 바로 저장한다."""
    f = getattr(self.collector, "issue_frame", None)
    data = {"lead_d": round(f.lead_d), "lead_rel": round(f.lead_rel * 3.6)} if f is not None and f.lead else {}
    note = " ".join(str(note).split())[:80]
    if note:
      data["note"] = note
    item = self.issues.add("mark", f.v if f is not None else 0.0, data)
    self.issues.flush(self.clock(), force=True)
    return next(i for i in self.issues.public() if i["id"] == item["id"])

  def issue_text(self, ids=None) -> str:
    d = self.dev.info()
    return self.issues.text(ids, f"{d.get('GitBranch')} {str(d.get('GitCommit') or '')[:7]}")

  # ---- 페어링 ----
  def tokens(self) -> dict:
    return store.load("tokens.json", {})

  def new_code(self):
    with self.lock:
      self.code = f"{secrets.randbelow(1_000_000):06d}"
      self.code_until = self.clock() + PAIR_WINDOW
      self.code_trusted = False
      self.fails = 0

  def new_trusted_code(self) -> str:
    """이미 연결된 기기(휴대폰 크롬·노트북)에서 새 기기용 코드를 만든다. 장치 화면이 필요 없어 주행 중에도 된다."""
    with self.lock:
      self.code = f"{secrets.randbelow(1_000_000):06d}"
      self.code_until = self.clock() + PAIR_WINDOW
      self.code_trusted = True
      self.fails = 0
      return self.code

  def pairing_active(self) -> bool:
    return self.clock() < self.code_until and (self.code_trusted or not self.settings_locked())

  def pair(self, code: str, name: str) -> str:
    with self.lock:
      now = self.clock()
      if now < self.locked_until:
        raise PermissionError(f"시도가 너무 많아요. {int(self.locked_until - now)}초 뒤에 다시 시도해 주세요.")
      if not self.pairing_active():
        raise PermissionError("지금은 연결할 수 없어요. '코드 다시 표시'를 누르고 장치 화면을 확인해 주세요.")
      if not hmac.compare_digest(code.strip(), self.code):
        self.fails += 1
        if self.fails >= MAX_FAILS:
          self.locked_until = now + LOCK_TIME
          self.fails = 0
        raise PermissionError("코드가 맞지 않아요.")
      token = secrets.token_hex(32)
      tokens = self.tokens()
      tokens[token] = {"name": (name or "기기")[:40], "paired": time.time()}  # noqa: TID251  벽시계 시각(표시용)
      store.save("tokens.json", tokens)
      self.code_until = 0.0  # 한 번 쓰면 바로 닫음
      return token

  def authed(self, token: str | None) -> bool:
    return bool(token) and any(hmac.compare_digest(token, t) for t in self.tokens())

  def limited(self, token: str | None) -> bool:
    """보조 화면 전용 토큰인가 (실시간 값 /api/events 만 볼 수 있음)"""
    info = self.tokens().get(token or "")
    return bool(info) and info.get("scope") == "display"

  def display_token(self) -> str:
    """보조 화면(ESP32)에 줄 읽기 전용 토큰. 이미 있으면 그대로 돌려줌"""
    with self.lock:
      tokens = self.tokens()
      for t, info in tokens.items():
        if info.get("scope") == "display":
          return t
      token = secrets.token_hex(32)
      tokens[token] = {"name": "보조 화면", "paired": time.time(), "scope": "display"}  # noqa: TID251  벽시계 시각(표시용)
      store.save("tokens.json", tokens)
      return token

  def update_alert(self):
    text = ""
    if self.pairing_active():
      addrs = ", ".join(f"{ip}:{PORT}" for ip in self.dev.ip_addresses()) or f"192.168.43.1:{PORT}"
      text = f"http://{addrs}  code {self.code}"  # 장치 글꼴에 한글이 없을 수 있어 영문만
    if text != self._last_alert:
      self.dev.set_pairing_alert(bool(text), text)
      self._last_alert = text

  # ---- 설정 ----
  def get_settings(self) -> dict:
    official = {}
    for k, spec in OFFICIAL_SETTINGS.items():
      official[k] = dict(spec, value=self.dev.get_param(k), help=help_for(k), section=section_of(k))
    jun = store.get_settings()
    # onroad: 예전 앱 호환을 위해 '설정 잠김' 의미로 보냄
    jsets = {k: dict(spec, value=jun[k], help=help_for(k)) for k, spec in store.JUNPILOT_SETTINGS.items()
             if not spec.get("hidden")}  # hidden: 저장·동작에는 쓰지만 설정 화면에는 안 보이는 값
    try:  # 차로 위치 보정 칸에 최근 주행 상태(몇 cm 치우쳤는지)를 같이 보여 줌
      from openpilot.junpilot.lane_center import describe
      if "lane_offset" in jsets:
        jsets["lane_offset"]["status"] = describe(store.load("lane_center.json", None), bool(jun.get("lane_center", True)))
    except Exception:
      pass
    try:  # 차로 가운데 학습: 상황별로 얼마나 배웠는지 한 줄
      from openpilot.junpilot import lane_learn
      if "center_learn" in jsets:
        jsets["center_learn"]["status"] = lane_learn.describe(store.load("lane_learn.json", None), bool(jun.get("center_learn", True)))
    except Exception:
      pass
    lvl = self.settings_level()
    for k, spec in jsets.items():
      w = live_settings.when(k)
      spec["when"] = w
      spec["editable"] = live_settings.allowed(k, lvl)
      spec["lock_hint"] = "" if spec["editable"] else live_settings.HINT[w]
    for spec in official.values():
      spec["when"] = "park"
      spec["editable"] = lvl == live_settings.LEVEL_ALL
      spec["lock_hint"] = "" if spec["editable"] else live_settings.HINT["park"]
    # onroad: 예전 앱은 이 값으로 설정 화면 전체를 잠금 (전부 바꿀 수 있을 때만 False). 새 앱·관리 페이지는 항목별 editable을 씀
    return {"onroad": self.settings_locked(), "driving": self.dev.is_onroad(), "level": lvl, "official": official,
            "junpilot": jsets, "sections": categories_payload(bool(official.get("AlphaLongitudinalEnabled", {}).get("value")))}

  def settings_locked(self) -> bool:
    """설정·업데이트·재부팅은 시동 꺼짐이거나, 켜져 있어도(유틸리티 모드 포함) P단에 멈춰 있을 때만 허용."""
    if not self.dev.is_onroad():
      return False
    return not (self.collector is not None and self.collector.is_parked())

  def settings_level(self) -> str:
    c = self.collector
    stopped_n = bool(c is not None and getattr(c, "is_stopped_n", lambda: False)())
    return live_settings.level(self.dev.is_onroad(), not self.settings_locked(), stopped_n)

  def set_settings(self, body: dict):
    lvl = self.settings_level()
    if lvl != live_settings.LEVEL_ALL:
      # 주행 중·N단: 값이 실제로 바뀌는 항목만 따짐 (같은 값을 다시 보내는 건 괜찮음)
      if any(self.dev.get_param(k) != v for k, v in (body.get("official") or {}).items()):
        raise PermissionError("오파 기본 설정은 P단에 멈추거나 시동을 끈 뒤 바꿔 주세요.")
      cur = store.get_settings()
      for k, v in (body.get("junpilot") or {}).items():
        if k in cur and cur[k] != v and not live_settings.allowed(k, lvl):
          label = store.JUNPILOT_SETTINGS[k]["label"]
          raise PermissionError(f"{label}: {live_settings.HINT[live_settings.when(k)]}.")
    for k, v in (body.get("official") or {}).items():
      spec = OFFICIAL_SETTINGS.get(k)
      if spec is None:
        raise KeyError(k)
      if spec["type"] == "bool" and not isinstance(v, bool):
        raise ValueError(f"{spec['label']}: 켜기/끄기 값이어야 해요.")
      if spec["type"] == "choice_str" and v not in spec["choices"]:
        raise ValueError(f"{spec['label']}: 허용되지 않는 값이에요.")
    store_changes = body.get("junpilot") or {}
    for k, v in store_changes.items():
      store.validate_setting(k, v)
    for k, v in (body.get("official") or {}).items():
      self.dev.put_param(k, v)
    if store_changes:
      store.set_settings(store_changes)

  # ---- 주행 리포트 / 맞춤 튜닝 ----
  def ai_summary(self) -> dict:
    """자가 학습 현황 (앱 AI 탭·관리 페이지)."""
    from openpilot.junpilot import cruise_learn, curve_learn

    def mtime(p):
      try:
        return int(os.path.getmtime(p))
      except OSError:
        return None
    s = store.get_settings()
    cl = curve_learn.CurveLearner()
    bins = curve_learn.describe(cl.bins)
    cr = cruise_learn.describe()
    cr_lr = cruise_learn.CruiseLearner()
    cr_total = sum(c["samples"] for c in cr["curve"]) + cr["margin_samples"] + sum(g["samples"] for g in cr["gap"])
    return {
      "curve": {"enabled": bool(s.get("curve_learn", True)), "total": sum(b["samples"] for b in bins),
                "kinds": len(bins), "full": sum(1 for b in bins if b["samples"] >= curve_learn.FULL_COUNT),
                "full_count": curve_learn.FULL_COUNT, "bins": bins, "updated": mtime(cl.path),
                "fine_total": sum(b["fine"] for b in bins), "pass_total": sum(b["passes"] for b in bins)},
      "cruise": dict(cr, enabled=bool(s.get("cruise_learn", True)), total=cr_total, updated=mtime(cr_lr.path)),
    }

  def report_status(self) -> dict:
    c = self.collector
    alive = c is not None and c.thread is not None and c.thread.is_alive()
    return {"running": alive, "error": c.last_error if c else "", "drives": len(tracker.list_drives(drives_dir())),
            "recording": bool(c and c.tracker.stats is not None)}

  def tuning(self) -> dict:
    return {"suggestions": tracker.tuning_suggestions(tracker.list_drives(drives_dir()), store.get_settings())}

  def apply_tuning(self, body: dict):
    key = body.get("key")
    if key not in store.JUNPILOT_SETTINGS:
      raise ValueError("적용할 수 없는 항목이에요.")
    allowed = {s["key"]: s["value"] for s in self.tuning()["suggestions"] if s.get("key")}
    if allowed.get(key) != body.get("value"):
      raise ValueError("추천 내용이 바뀌었어요. 새로고침한 뒤 다시 시도해 주세요.")
    self.set_settings({"junpilot": {key: body["value"]}})

  # ---- 주행 기록 ----
  def routes(self) -> list[dict]:
    root = self.dev.log_root()
    groups: dict[str, dict] = {}
    try:
      names = os.listdir(root)
    except OSError:
      return []
    for d in names:
      path = os.path.join(root, d)
      if "--" not in d or not os.path.isdir(path):
        continue
      route, seg = d.rsplit("--", 1)
      if not seg.isdigit():
        continue
      g = groups.setdefault(route, {"route": route, "segments": [], "size": 0, "mtime": 0.0, "kinds": set()})
      g["segments"].append(int(seg))
      for f in os.listdir(path):
        fp = os.path.join(path, f)
        if os.path.isfile(fp):
          st = os.stat(fp)
          g["size"] += st.st_size
          g["mtime"] = max(g["mtime"], st.st_mtime)
          for kind, fnames in ROUTE_FILES.items():
            if f in fnames:
              g["kinds"].add(kind)
    out = []
    for g in groups.values():
      g["segments"].sort()
      g["kinds"] = sorted(g["kinds"])
      out.append(g)
    out.sort(key=lambda g: g["mtime"], reverse=True)
    return out

  def route_files(self, route: str, kinds: list[str], segments: list[int] | None) -> list[tuple[str, str]]:
    if "/" in route or ".." in route:
      raise ValueError("잘못된 경로예요.")
    root = self.dev.log_root()
    files = []
    for g in self.routes():
      if g["route"] != route:
        continue
      for seg in g["segments"]:
        if segments and seg not in segments:
          continue
        segdir = os.path.join(root, f"{route}--{seg}")
        for kind in kinds:
          for fname in ROUTE_FILES.get(kind, ()):
            fp = os.path.join(segdir, fname)
            if os.path.isfile(fp):
              files.append((f"{seg:03d}_{fname}", fp))
              break
    # 쉐도잉 기록(내 운전 습관): 작아서 항상 같이 보냄. NAS 분석기가 이걸로 배움
    try:
      from openpilot.junpilot import shadow_log
      sp = shadow_log.path_for(route)
      if os.path.isfile(sp) and files:
        files.append(("shadow.jsonl", sp))
    except Exception:
      pass
    if not files:
      raise FileNotFoundError("보낼 파일이 없어요.")
    return files

  def send(self, body: dict) -> dict:
    if self.job and self.job.state in ("대기", "자막 만드는 중", "전송 중"):
      raise RuntimeError("이미 전송 중인 작업이 있어요.")
    route = str(body.get("route", ""))
    kinds = [k for k in body.get("kinds", ["qlog"]) if k in ROUTE_FILES] or ["qlog"]
    if "qlog" not in kinds:
      kinds = ["qlog"] + kinds  # 요약 로그는 작아서(구간당 0.5MB) 분석용으로 항상 같이 보냄
    segments = [int(x) for x in (body.get("segments") or [])] or None
    files = self.route_files(route, kinds, segments)
    meta = {"route": route, "kinds": kinds, "note": str(body.get("note", ""))[:500],
            "device": self.dev.info(), "settings": self.get_settings(), "sent_at": time.strftime("%Y-%m-%d %H:%M:%S")}
    bundle = time.strftime("%Y%m%d-%H%M%S") + "_" + route
    self.job = drive.UploadJob(bundle, files, meta)
    self.job.start()
    return self.job.status()


def app_version() -> dict:
  try:
    with open(os.path.join(APP_DIR, "version.json")) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {"versionCode": 0, "versionName": ""}


def _private(addr: str) -> bool:
  try:
    ip = ipaddress.ip_address(addr)
  except ValueError:
    return False
  return ip.is_private or ip.is_loopback


PIECE_STALL = 10.  # 초. 소켓에 더 쓸 수 없는 시간이 이만큼 이어지면 전송 자리를 비운다.


def _pending_bytes(conn):
  """Linux TCP bytes still queued or awaiting acknowledgement."""
  if sys.platform == "linux":
    import fcntl
    import termios
    try:
      return int.from_bytes(fcntl.ioctl(conn, termios.TIOCOUTQ, bytes(4)), sys.byteorder)
    except (AttributeError, OSError, ValueError):
      pass
  return None


def send_piece(conn, data, rate=None):
  """Send one unbuffered HTTP body. Only the phone's ACK confirms receipt."""
  def write(view):
    # sendall applies one deadline to the entire buffer. Each successful
    # partial send instead gives the remaining bytes a fresh idle timeout.
    last_progress = time.monotonic()
    pending = None
    while view:
      if rate is not None and not rate():
        raise InterruptedError("live transfer paused")
      try:
        sent = conn.send(view)
      except TimeoutError:
        # A full socket may remain non-writable while the peer is draining it.
        queued = _pending_bytes(conn)
        now = time.monotonic()
        if pending is not None and queued is not None and queued < pending:
          last_progress = now
        pending = queued
        if now - last_progress >= PIECE_STALL:
          raise
        continue
      if not sent:
        raise ConnectionError("socket closed")
      view = view[sent:]
      last_progress = time.monotonic()
      pending = None

  old = conn.gettimeout()
  conn.settimeout(min(0.25, PIECE_STALL))
  try:
    if rate is not None:
      return send_video(write, data, rate)
    view = memoryview(data)
    for offset in range(0, len(view), 64 * 1024):
      write(view[offset:offset + 64 * 1024])
    return True
  except OSError:
    return False
  finally:
    try:
      conn.settimeout(old)
    except OSError:
      pass


def send_video(write, data, rate, clock=time.monotonic, sleep=time.sleep):
  """Pace only the HTTP worker. An interrupted piece stays unacknowledged."""
  view = memoryview(data)
  for offset in range(0, len(view), 64 * 1024):
    chunk = view[offset:offset + 64 * 1024]
    limit = rate()
    if not limit:
      return False
    start = clock()
    sleep(len(chunk) / limit)
    current = rate()
    if not current:
      return False
    if current < limit:
      sleep(max(0, len(chunk) / current - (clock() - start)))
      if not rate():
        return False
    write(chunk)
  return True


def make_handler(app: App):
  class Handler(BaseHTTPRequestHandler):
    server_version = "junpilot"

    def log_message(self, *args):
      pass

    def _token(self):
      auth = self.headers.get("Authorization") or ""
      if auth.startswith("Bearer "):
        return auth[7:].strip()
      for part in (self.headers.get("Cookie") or "").split(";"):
        k, _, v = part.strip().partition("=")
        if k == COOKIE:
          return v
      return None

    def _send(self, code: int, obj=None, body: bytes | None = None, ctype="application/json; charset=utf-8", headers=None, piece=False, video=False):
      if body is None:
        body = json.dumps(obj, ensure_ascii=False).encode()
      self.send_response(code)
      self.send_header("Content-Type", ctype)
      self.send_header("Content-Length", str(len(body)))
      self.send_header("Cache-Control", "no-store")
      for k, v in (headers or {}).items():
        self.send_header(k, v)
      self.end_headers()
      if piece:
        def rate():
          return getattr(app.collector, "video_rate", 2 * 1024**2) if app.transfer.healthy() else 0
        if not send_piece(self.connection, body, rate if video else None):
          self.close_connection = True
      else:
        self.wfile.write(body)

    def _body(self) -> dict:
      n = int(self.headers.get("Content-Length") or 0)
      if n > 1_000_000:
        raise ValueError("요청이 너무 커요.")
      return json.loads(self.rfile.read(n) or b"{}")

    def _guard(self) -> bool:
      if not _private(self.client_address[0]):
        self._send(403, {"error": "같은 와이파이나 핫스팟에서만 접속할 수 있어요."})
        return False
      return True

    def _safe(self, fn, method: str):
      """어떤 오류가 나도 연결을 그냥 끊지 않고 오류 내용을 돌려준다 (브라우저의 'Failed to fetch' 방지)."""
      try:
        fn()
      except (BrokenPipeError, ConnectionResetError):
        pass
      except Exception as e:
        _log_error(f"{method} {self.path}")
        try:
          self._send(500, {"error": f"서버 오류가 발생했어요: {type(e).__name__}: {e}"})
        except OSError:
          pass

    def do_GET(self):
      self._safe(self._get, "GET")

    def do_POST(self):
      self._safe(self._post, "POST")

    def _stream(self):
      """서버 전송 이벤트(SSE): 휴대폰 앱이 실시간 상태와 이벤트를 받는다."""
      q = app.broadcaster.subscribe()
      try:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        self.wfile.write(b": hello\n\n")
        self.wfile.flush()
        while True:
          try:
            msg = q.get(timeout=10)
          except queue.Empty:
            msg = ": ping\n\n"  # 연결 유지
          self.wfile.write(msg.encode())
          self.wfile.flush()
      except (BrokenPipeError, ConnectionResetError, OSError):
        pass
      finally:
        app.broadcaster.unsubscribe(q)

    def _get(self):
      if not self._guard():
        return
      path = urlparse(self.path).path
      if path in ("/", "/index.html"):
        with open(INDEX_HTML, "rb") as f:
          return self._send(200, body=f.read(), ctype="text/html; charset=utf-8")
      if path == "/api/app/version":
        return self._send(200, app_version())
      if path == "/app/junpilot.apk":
        apk = os.path.join(APP_DIR, "junpilot.apk")
        if not os.path.isfile(apk):
          return self._send(404, {"error": "앱 파일이 없어요."})
        with open(apk, "rb") as f:
          return self._send(200, body=f.read(), ctype="application/vnd.android.package-archive",
                            headers={"Content-Disposition": 'attachment; filename="junpilot.apk"'})
      if path in ("/app/display-v1.bin", "/app/display-v2.bin"):
        # 보조 화면(ESP32) 무선 업데이트용 펌웨어. 폰 앱이 받아서 블루투스로 넘김
        fw = os.path.join(APP_DIR, path.rsplit("/", 1)[1])
        if not os.path.isfile(fw):
          return self._send(404, {"error": "보조 화면 펌웨어 파일이 없어요."})
        with open(fw, "rb") as f:
          return self._send(200, body=f.read(), ctype="application/octet-stream")
      if path == "/api/discovery":
        query = parse_qs(urlparse(self.path).query)
        try:
          result = discovery.reply(app, query.get("nonce", [""])[0], query.get("key_id", [""])[0],
                                   self.connection.getsockname()[0], self.server.server_address[1])
        except (ValueError, TypeError):
          return self._send(400, {"error": "잘못된 검색 요청이에요."})
        return self._send(200, result)
      if path == "/api/ping":
        return self._send(200, {"paired": app.authed(self._token()), "pairing": app.pairing_active()})
      if not app.authed(self._token()):
        return self._send(401, {"error": "기기 연결이 필요해요."})
      if app.limited(self._token()) and path != "/api/events":
        return self._send(403, {"error": "보조 화면 연결은 실시간 값만 볼 수 있어요."})
      try:
        if path == "/api/ai-log":
          return self._send(200, app.transfer.status(self._token()))
        if path == "/api/display_token":
          return self._send(200, {"token": app.display_token()})
        if path == "/api/status":
          return self._send(200, {"device": app.dev.info(), "onroad": app.dev.is_onroad(), "parked": app.dev.is_onroad() and not app.settings_locked(),
                                  "gear": app.collector.gear_info() if app.collector else None,
                                  "drive": {"configured": bool(drive.get_config()["url"]) or gdrive.connected(),
                                            "google": gdrive.connected()},
                                  "nmirror": app.nmirror.status() if app.nmirror else None,
                                  "job": app.job.status() if app.job else None,
                                  "report": app.report_status(),
                                  "dev_mode": bool(store.load("dev.json", {}).get("on", False)),
                                  "update_progress": update_progress(),
                                  "branch": app.dev.branch_state()})
        if path == "/api/calibration":
          return self._send(200, app.dev.calibration(getattr(app.collector, "last_calibration", None)))
        if path == "/api/settings":
          return self._send(200, app.get_settings())
        if path == "/api/routes":
          return self._send(200, {"routes": app.routes()})
        if path == "/api/state":
          return self._send(200, {"state": app.collector.last_state if app.collector else {}})
        if path == "/api/drives":
          return self._send(200, {"drives": tracker.list_drives(drives_dir())})
        if path.startswith("/api/drives/"):
          return self._send(200, tracker.load_drive(drives_dir(), path.rsplit("/", 1)[1]))
        if path == "/api/issues":
          return self._send(200, {"items": app.issues.public(), "keep_days": KEEP_DAYS})
        if path == "/api/issues/text":
          return self._send(200, {"text": app.issue_text()})
        if path == "/api/cluster_test":
          from openpilot.junpilot import cluster_test
          return self._send(200, cluster_test.status())
        if path == "/api/changelog":
          from openpilot.common.basedir import BASEDIR
          from openpilot.junpilot import changelog
          return self._send(200, {"items": changelog.history(BASEDIR)})
        if path == "/api/ai":
          return self._send(200, app.ai_summary())
        if path == "/api/style":
          from openpilot.junpilot import drive_style, inner_learn
          st = store.get_settings()
          return self._send(200, dict(drive_style.describe(), inner=inner_learn.describe(inner_learn.saved(), bool(st.get("inner_guard")),
                                                                                      bool(st.get("style_learn", True)))))
        if path == "/api/netlog":
          from openpilot.junpilot import net_watch
          ent = net_watch.recent(300)
          return self._send(200, {"summary": net_watch.summarize(ent), "events": [e for e in ent if e.get("ev") != "signal"][-40:],
                                  "signal": [e for e in ent if e.get("ev") == "signal"][-10:]})
        if path == "/api/nas":
          from openpilot.junpilot import nas_sync
          return self._send(200, nas_sync.public_status())
        if path == "/api/gdrive":
          return self._send(200, {"client": gdrive.client() is not None, "connected": gdrive.connected(),
                                  "login": app.gdrive_login.status() if app.gdrive_login else None})
        if path == "/api/cruise_learn":
          from openpilot.junpilot import cruise_learn
          return self._send(200, cruise_learn.describe())
        if path == "/api/curve_learn":
          from openpilot.junpilot import curve_learn
          return self._send(200, {"bins": curve_learn.describe(curve_learn.CurveLearner().bins)})
        if path == "/api/tuning":
          return self._send(200, app.tuning())
        if path == "/api/events":
          return self._stream()
        if path == "/api/job":
          return self._send(200, {"job": app.job.status() if app.job else None})
        if path.startswith("/api/download_all/"):
          # 한 주행의 모든 구간을 zip 하나로 (로그는 이미 압축돼 있어 그대로 담음)
          _, _, _, route, kind = path.split("/", 4)
          route = unquote(route)
          files = app.route_files(route, [kind], None)
          self.send_response(200)
          self.send_header("Content-Type", "application/zip")
          self.send_header("Content-Disposition", f'attachment; filename="{route}_{kind}.zip"')
          self.send_header("Connection", "close")
          self.end_headers()
          self.close_connection = True
          with zipfile.ZipFile(_StreamWriter(self.wfile), "w", zipfile.ZIP_STORED, allowZip64=True) as zf:
            for name, fp in files:
              with open(fp, "rb") as src, zf.open(zipfile.ZipInfo(name), "w", force_zip64=True) as dst:
                while chunk := src.read(1 << 20):
                  dst.write(chunk)
          return None
        if path.startswith("/api/download/"):
          _, _, _, route, seg, kind = path.split("/", 5)
          name, fp = app.route_files(unquote(route), [kind], [int(seg)])[0]
          fname = name.replace("/", "_")
          self.send_response(200)
          self.send_header("Content-Type", "application/octet-stream")
          self.send_header("Content-Length", str(os.path.getsize(fp)))
          self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
          self.end_headers()
          with open(fp, "rb") as f:  # 원본 로그는 커서 나눠 보낸다
            while chunk := f.read(1 << 20):
              self.wfile.write(chunk)
          return None
      except FileNotFoundError as e:
        return self._send(404, {"error": str(e)})
      except (KeyError, ValueError, IndexError) as e:
        return self._send(400, {"error": f"잘못된 요청이에요: {e}"})
      except Exception as e:
        _log_error(f"GET {path}")
        return self._send(500, {"error": f"서버 오류가 발생했어요: {type(e).__name__}: {e}"})
      self._send(404, {"error": "없는 주소예요."})

    def _post(self):
      if not self._guard():
        return
      path = urlparse(self.path).path
      try:
        body = self._body()
        if path == "/api/pair":
          token = app.pair(str(body.get("code", "")), str(body.get("name", "")))
          app.update_alert()
          cookie = f"{COOKIE}={token}; Path=/; Max-Age=315360000; HttpOnly; SameSite=Strict"
          res = {"ok": True, "token": token} if body.get("client") == "app" else {"ok": True}
          return self._send(200, res, headers={"Set-Cookie": cookie})
        if path == "/api/show_code":
          if app.settings_locked():
            return self._send(403, {"error": "P단에 멈춘 뒤 연결 코드를 요청해 주세요."})
          if app.clock() < app.locked_until:
            return self._send(403, {"error": "연결 시도가 많아요. 잠시 뒤 다시 요청해 주세요."})
          if not app.pairing_active():
            app.new_code()
          app.update_alert()
          result = {"ok": True, "pairing": app.pairing_active(),
                    "expires_in": max(0, int(app.code_until - app.clock()))}
          # 기기 설정의 코드 대화상자만 로컬 요청으로 실제 코드를 읽는다.
          if ipaddress.ip_address(self.client_address[0]).is_loopback:
            result["code"] = app.code
          return self._send(200, result)
        if not app.authed(self._token()):
          return self._send(401, {"error": "기기 연결이 필요해요."})
        if app.limited(self._token()):
          return self._send(403, {"error": "보조 화면 연결은 실시간 값만 볼 수 있어요."})
        if path == "/api/ai-log":
          return self._send(200, app.transfer.configure(self._token(), body))
        if path in ("/api/ai-log/next", "/api/ai-log/ack"):
          ack = body["key"] if path.endswith("/ack") else None
          if ack is None and not app.piece_lock.acquire(blocking=False):
            return self._send(409, {"error": "전송 중"})
          try:
            piece = app.transfer.phone(self._token(), ack, body.get("protocol", 1))
            driving = app.dev.is_onroad()
            headers = {"X-Junpilot-Onroad": "1" if driving else "0"}
            if not piece:
              return self._send(200, {"ok": True}, headers=headers)
            key, data = piece
            return self._send(200, body=data, ctype="application/octet-stream",
                              headers={**headers, "X-Junpilot-Piece": key}, piece=True, video=driving and ".hevc.jp" in key)
          finally:
            if ack is None:
              app.piece_lock.release()
        if path == "/api/pair_code":
          return self._send(200, {"code": app.new_trusted_code(), "minutes": PAIR_WINDOW // 60})
        if path == "/api/gdrive/login":
          if app.gdrive_login:
            app.gdrive_login.stop()
          app.gdrive_login = gdrive.Login()
          app.gdrive_login.start()
          return self._send(200, app.gdrive_login.status())
        if path == "/api/cluster_test":
          from openpilot.junpilot import cluster_test
          if body.get("on"):
            cluster_test.start()
          else:
            cluster_test.stop()
          return self._send(200, cluster_test.status())
        if path == "/api/nas":
          from openpilot.junpilot import nas_sync
          try:
            if body.get("clear"):
              nas_sync.clear_config()
            else:
              nas_sync.set_config(str(body.get("url", "")))
          except ValueError as e:
            return self._send(400, {"error": str(e)})
          return self._send(200, nas_sync.public_status())
        if path == "/api/nas/sync":
          from openpilot.junpilot import nas_sync
          return self._send(200, {"sent": nas_sync.sync_once(), **nas_sync.public_status()})
        if path == "/api/gdrive/client":
          try:
            gdrive.set_client(str(body.get("client_id", "")), str(body.get("client_secret", "")))
          except ValueError as e:
            return self._send(400, {"error": str(e)})
          return self._send(200, {"ok": True})
        if path == "/api/gdrive/logout":
          gdrive.disconnect()
          return self._send(200, {"ok": True})
        if path == "/api/dev_mode":
          # 개발자 모드: 구글 드라이브 전송·원본 로그 등 개발용 기능 보이기
          store.save("dev.json", {"on": bool(body.get("on"))})
          return self._send(200, {"ok": True, "dev_mode": bool(body.get("on"))})
        if path == "/api/style/reset":
          from openpilot.junpilot import drive_style, inner_learn
          store.save(inner_learn.FILE, {})
          with open(store._path(inner_learn.FILE) + ".reset", "w"):
            pass
          learner = drive_style.DriveStyle()
          learner.reset()
          with open(learner.path + ".reset", "w"):  # 주행 중이면 제어 프로세스가 1초 안에 지움
            pass
          return self._send(200, {"ok": True})
        if path == "/api/cruise_learn/reset":
          from openpilot.junpilot import cruise_learn
          learner = cruise_learn.CruiseLearner()
          learner.reset()
          with open(learner.path + ".reset", "w"):  # 주행 중이면 제어 프로세스가 1초 안에 지움
            pass
          return self._send(200, {"ok": True})
        if path == "/api/curve_learn/reset":
          from openpilot.junpilot import curve_learn
          learner = curve_learn.CurveLearner()
          learner.reset()  # 꺼져 있을 때 바로 지움
          with open(learner.path + ".reset", "w"):  # 주행 중이면 조향 프로세스가 1초 안에 지움
            pass
          return self._send(200, {"ok": True})
        if path == "/api/settings":
          app.set_settings(body)
          return self._send(200, app.get_settings())
        if path == "/api/tuning/apply":
          app.apply_tuning(body)
          return self._send(200, app.tuning())
        if path == "/api/issues/mark":
          return self._send(200, {"item": app.mark_issue(body.get("note", ""))})
        if path == "/api/issues/delete":
          ids = body.get("ids")
          if ids != "all" and not (isinstance(ids, list) and ids and all(type(i) is int for i in ids)):
            raise ValueError("지울 항목을 골라 주세요.")
          app.issues.remove(None if ids == "all" else ids)
          app.issues.flush(app.clock(), force=True)
          return self._send(200, {"items": app.issues.public()})
        if path == "/api/drive":
          drive.set_config(str(body.get("url", "")), str(body.get("secret", "")))
          return self._send(200, {"ok": True})
        if path == "/api/send":
          return self._send(200, {"job": app.send(body)})
        if path == "/api/update/check":
          return self._send(200, {"ok": app.dev.check_update()})
        if path == "/api/update/download":
          if app.settings_locked():
            return self._send(403, {"error": "주행 중에는 업데이트를 받을 수 없어요. P단에 두고 멈춘 상태에서 다시 시도해 주세요."})
          return self._send(200, {"ok": app.dev.check_update(download=True)})
        if path == "/api/branch":
          if app.settings_locked():
            raise PermissionError("주행 중에는 판을 바꿀 수 없어요. 시동을 끄거나 P단에 멈춘 뒤 바꿔 주세요.")
          ok = app.dev.set_branch(str(body.get("branch", "")))
          return self._send(200, {"ok": ok, "branch": app.dev.branch_state()})
        if path == "/api/reboot":
          if app.settings_locked():
            raise PermissionError("주행 중에는 재부팅할 수 없어요. P단에 두고 멈춘 상태에서 해 주세요.")
          app.dev.reboot()
          return self._send(200, {"ok": True})
        if path == "/api/calibration/reset":
          if app.settings_locked():
            raise PermissionError("주행 중에는 초기화할 수 없어요. P단에 두고 멈춘 상태에서 해 주세요.")
          app.dev.reset_calibration()
          return self._send(200, {"ok": True})
        if path == "/api/unpair":
          tokens = app.tokens()
          tokens.pop(self._token(), None)
          store.save("tokens.json", tokens)
          return self._send(200, {"ok": True})
      except PermissionError as e:
        return self._send(403, {"error": str(e)})
      except (KeyError, ValueError, RuntimeError, FileNotFoundError) as e:
        return self._send(400, {"error": str(e)})
      except Exception as e:
        _log_error(f"POST {path}")
        return self._send(500, {"error": f"서버 오류가 발생했어요: {type(e).__name__}: {e}"})
      self._send(404, {"error": "없는 주소예요."})

  return Handler


def _log_error(where: str):
  """오류를 /data/junpilot/server_error.log 에 남김 (복구 페이지 '진단'에서 확인)."""
  import traceback
  try:
    with open(os.path.join(store.data_dir(), "server_error.log"), "a") as f:
      f.write(f"--- {time.strftime('%Y-%m-%d %H:%M:%S')} {where}\n{traceback.format_exc()}\n")
  except OSError:
    pass


def main():
  from openpilot.junpilot.device import Device
  try:
    app = App(Device())
    ThreadingHTTPServer.daemon_threads = True
    httpd = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(app))
  except Exception:
    _log_error("시작")
    raise
  threading.Thread(target=httpd.serve_forever, daemon=True).start()  # 웹서버를 먼저 띄운다
  threading.Thread(target=discovery.serve, args=(app, PORT), daemon=True, name="junpilot-discovery").start()
  try:
    app.transfer.start()
  except Exception:
    _log_error("AI 학습 기록")
  try:
    from openpilot.junpilot.ready import run_watcher
    threading.Thread(target=run_watcher, daemon=True, name="ready").start()
  except Exception:
    _log_error("READY 감지")
  try:
    from openpilot.junpilot.nmirror import NMirrorServer
    app.nmirror = NMirrorServer(ip_addresses=app.dev.ip_addresses)
    app.nmirror.start()
  except Exception:
    _log_error("엔미러 연동")
  try:
    from openpilot.junpilot.collector import Collector
    app.collector = Collector(app.broadcaster, app.issues)
    app.collector.start()
  except Exception:
    _log_error("주행 기록기")
  try:
    from openpilot.junpilot import backfill
    backfill.start(app)
  except Exception:
    _log_error("지난 주행 리포트")
  try:
    from openpilot.junpilot import net_watch
    net_watch.start()
  except Exception:
    _log_error("와이파이 연결 기록")
  try:
    from openpilot.junpilot import nas_sync
    nas_sync.start()
  except Exception:
    _log_error("NAS 학습 기록 보내기")
  was_onroad = False
  started = time.monotonic()
  recorded = False
  while True:
    try:
      onroad = app.dev.is_onroad()
      if not recorded and time.monotonic() - started > 120:
        # 2분 이상 정상 동작한 버전은 복구 서버의 '되돌리기' 목록에 기록
        from openpilot.common.basedir import BASEDIR
        from openpilot.junpilot.recovery import record_good_commit
        record_good_commit(op_dir=BASEDIR, data_dir=store.data_dir())
        recorded = True
      if was_onroad and not onroad:
        app.new_code()  # 시동 끌 때마다 새 코드를 잠시 표시
      was_onroad = onroad
      app.update_alert()
    except Exception:
      _log_error("반복 작업")
      time.sleep(10)
    time.sleep(2)


if __name__ == "__main__":
  main()

