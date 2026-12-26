"""Transfer immutable 4 MiB pieces offroad. Only the selected phone may claim them."""
import hashlib
import json
import threading
import time

from openpilot.junpilot import gdrive, net_watch, store
from openpilot.junpilot.live_transfer import phone_live
from openpilot.junpilot.ai_archive import CONFIG, ROAD, ROUTE, Archive, recording, root, segments, settings

CHUNK = 4 * 1024 * 1024


def owner(token):
  return hashlib.sha256(token.encode()).hexdigest()


def wifi(ssid):
  iface = net_watch._wifi_iface()
  if not iface or not ssid:
    return False
  state = net_watch.read_state(iface, False)
  route = net_watch._run(["ip", "-4", "route", "get", "1.1.1.1"])
  return state.get("ssid") == ssid and state["oper"] == "up" and f" dev {iface} " in f" {route} "


def files(dev, folder):
  for p in sorted(folder.glob("*.jpa")):
    if p.stem.isdigit() and not p.is_symlink() and p.stat().st_size:
      yield p.name, p
  events = sorted(folder.glob("*.event"))
  if not events:
    return
  dirs = segments(dev, folder.name)
  wanted = set()
  for p in events:
    if p.is_symlink():
      continue
    event = json.loads(p.read_text(encoding="utf8"))
    n = int(event["segment"])
    wanted.update(range(max(0, n - 1), n + 2))
    yield p.name, p
  for n in sorted(wanted):
    if n in dirs and recording(dev, dirs[n]):
      raise RuntimeError("원본 기록 종료 대기")
    for filename in ROAD:
      p = folder / "road" / f"{n:05d}_{filename}"
      if (not p.exists() or p.parent.is_symlink()) and n in dirs:
        p = dirs[n] / filename
      if p.parent.is_symlink():
        continue
      if p.is_file() and not p.is_symlink() and p.stat().st_size:
        yield f"{n:05d}_{filename}", p


def plan(dev, folder):
  manifest = {"version": 1, "route": folder.name, "parts": {}, "missing": []}
  present = set()
  for name, path in files(dev, folder):
    size = path.stat().st_size
    parts = []
    for i, offset in enumerate(range(0, size, CHUNK)):
      part = name if size <= CHUNK else f"{name}.part{i:04d}"
      parts.append(part)
      yield part, path, offset, min(CHUNK, size - offset)
    manifest["parts"][name] = {"size": size, "parts": parts}
    present.add(name)
  for event in folder.glob("*.event"):
    if event.is_symlink():
      continue
    if event.is_symlink():
      continue
    seg = json.loads(event.read_text(encoding="utf8"))["segment"]
    for n in range(max(0, seg-1), seg+2):
      for file in ROAD:
        name = f"{n:05d}_{file}"
        if name not in present:
          manifest["missing"].append(name)
  manifest["missing"] = sorted(set(manifest["missing"]))
  if present:
    data = json.dumps(manifest, sort_keys=True).encode()
    yield "complete.json", data, 0, len(data)


def read_piece(source, offset, size):
  if isinstance(source, bytes):
    return source
  with source.open("rb") as f:
    f.seek(offset)
    data = f.read(size)
  if len(data) != size:
    raise OSError("원본이 변경됨")
  return data


def verified(parent, name, data):
  q = f"'{parent}' in parents and name = '{name}' and trashed = false"
  r = gdrive._request("GET", gdrive.FILES_URL, headers=gdrive._auth(),
                      params={"q": q, "fields": "files(size,md5Checksum)"}, timeout=15)
  r.raise_for_status()
  md5 = hashlib.md5(data, usedforsecurity=False).hexdigest()
  return any(int(x.get("size", -1)) == len(data) and x.get("md5Checksum") == md5 for x in r.json()["files"])


class Transfer:
  def __init__(self, dev):
    self.dev = dev
    self.archive = Archive(dev)
    self.lock = threading.Lock()
    self.message = "전송 대기"
    self.pending = None
    self.off_since = None
    self.sent = 0
    self.parents = {}
    self.live_pending = None
    self.healthy = lambda: False

  def status(self, token):
    cfg = store.load(CONFIG, {})
    return {**settings(), "live": cfg.get("live", False), "protocol": 2, "mine": cfg.get("owner") == owner(token), "phone": cfg.get("phone", ""),
            "recording": self.archive.state, "frames": self.archive.frames, "gaps": self.archive.gaps,
            "video": self.archive.video_status,
            "onroad": self.dev.is_onroad(), "message": self.message, "sent": self.sent}

  def configure(self, token, body):
    if self.dev.is_onroad():
      raise PermissionError("주행 종료 후 변경해 주세요.")
    mode = body.get("mode")
    ssid = str(body.get("ssid", "")).strip() if mode == "direct" else ""
    if mode not in ("off", "phone", "direct") or (mode == "direct" and not 0 < len(ssid) <= 32):
      raise ValueError("전송 방식과 Wi-Fi 이름을 확인해 주세요.")
    if mode == "direct" and not gdrive.connected():
      raise ValueError("관리 페이지에서 Google Drive를 먼저 연결해 주세요.")
    with self.lock:
      self.pending = None
      self.live_pending = None
      self.parents.clear()
      store.save(CONFIG, {"mode": mode, "record": body.get("record", True) is True, "ssid": ssid,
                          "live": mode == "phone" and body.get("protocol") == 2,
                          "owner": owner(token) if mode == "phone" else "",
                          "phone": str(body.get("phone", ""))[:60] if mode == "phone" else ""})
      self.message = "전송 대기" if mode != "off" else "자동 전송 꺼짐"
    return self.status(token)

  def ready(self):
    if self.dev.is_onroad() or self.archive.writing:
      self.off_since = None
      return False
    if self.off_since is None:
      self.off_since = time.monotonic()
    return time.monotonic() - self.off_since >= 30

  def next_piece(self, legacy_only=False):
    for folder in sorted(root().iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
      if not folder.is_dir() or folder.is_symlink() or not ROUTE.fullmatch(folder.name):
        continue
      ledger = folder / "received.sent"
      if legacy_only and not ledger.exists():
        continue
      if (folder / "phone.complete").exists() or any(folder.glob("phone-*.sent")):
        continue
      done = set(ledger.read_text().splitlines()) if ledger.exists() else set()
      if "complete.json" in done:
        continue
      for name, src, start, size in plan(self.dev, folder):
        if name not in done:
          data = read_piece(src, start, size)
          digest = hashlib.sha256(data).hexdigest()
          key = f"{folder.name}/{name}/{digest}"
          self.pending = (key, ledger, name)
          return key, data
    self.message = "전송 대기"
    return None

  def finish(self, key):
    if self.pending is None or self.pending[0] != key:
      raise ValueError("다시 받아 주세요.")
    _, ledger, name = self.pending
    with ledger.open("a") as f:
      f.write(name + "\n")
    if name == "complete.json":
      # Release only archive links, never logger originals, after all chunks are acknowledged.
      pins = ledger.parent / "road"
      if pins.is_dir() and not pins.is_symlink():
        for p in pins.iterdir():
          if p.name.partition("_")[0].isdigit() and p.name.partition("_")[2] in ROAD:
            p.unlink(missing_ok=True)
    self.sent += 1
    self.pending = None
    self.message = "휴대폰 저장 확인" if settings()["mode"] == "phone" else "Drive 저장 확인"

  def phone(self, token, ack=None, protocol=1):
    with self.lock:
      cfg = store.load(CONFIG, {})
      if cfg.get("mode") != "phone" or cfg.get("owner") != owner(token):
        raise PermissionError("지정된 휴대폰만 받을 수 있어요.")
      if cfg.get("live") and protocol == 2:
        if ack is not None and self.pending and self.pending[0] == ack:
          self.finish(ack)
          return
        piece = phone_live(self, owner(token), ack)
        if ack is not None or piece or self.dev.is_onroad() or self.archive.writing:
          return piece
        return self.next_piece(legacy_only=True)
      if not self.ready():
        return None
      if ack is not None:
        self.finish(ack)
        return None
      return self.next_piece()

  def direct(self):
    cfg = settings()
    if cfg["mode"] != "direct" or not self.ready() or not wifi(cfg["ssid"]) or not gdrive.connected():
      return False
    with self.lock:
      if settings() != cfg or not self.ready():
        return False
      piece = self.next_piece()
    if not piece:
      return False
    key, data = piece
    route, name, _ = key.split("/")
    if route not in self.parents:
      parent = gdrive.folder(gdrive.ROOT_FOLDER)["id"]
      self.parents[route] = gdrive.folder("AI-" + route, parent)["id"]
    parent = self.parents[route]
    if not verified(parent, name, data):
      if settings() != cfg or not self.ready() or not wifi(cfg["ssid"]):
        return False
      gdrive.upload(name, parent, len(data), [data])
      if not verified(parent, name, data):
        raise RuntimeError("업로드 확인 실패")
    with self.lock:
      self.finish(key)
    return True

  def loop(self):
    while True:
      try:
        if self.ready() and self.direct():
          continue
      except Exception:
        self.parents.clear()
        self.message = "연결 또는 파일 확인 실패 · 재시도 대기"
      time.sleep(10)

  def start(self):
    self.archive.start()
    threading.Thread(target=self.loop, daemon=True, name="ai-drive").start()
