"""Off the model thread: bounded feature archive and road-only event references."""
import json
import os
from pathlib import Path
import re
import shutil
import socket
import stat
import struct
import threading
import time

from openpilot.junpilot import store
from openpilot.junpilot.ai_record import CONTROL, MISSING, MODEL_SIZE, RECORD, SCHEMA, PREFIX, endpoint

LIMIT = 1024**3
VIDEO_LIMIT = 4 * 1024**3
RESERVE = 3 * 1024**3
ROUTE = re.compile(r"[a-zA-Z0-9_-]{1,100}")
EVENTS = {"mark", "steer_loose", "line_cross", "steer_shake", "hard_brake", "op_off"}
ROAD = ("fcamera.hevc", "ecamera.hevc", "rlog.zst")
CONFIG = "ai-transfer.json"


def settings():
  cfg = store.load(CONFIG, {})
  return {"mode": cfg.get("mode", "off"), "ssid": cfg.get("ssid", ""), "record": cfg.get("record", True)}


def param(dev, key):
  val = dev.get_param(key)
  return val.decode() if isinstance(val, bytes) else str(val or "")


def root():
  p = Path(store.data_dir()) / "ai-v1"
  p.mkdir(mode=0o700, exist_ok=True)
  return p


def current(dev):
  route = param(dev, "CurrentRoute")
  return route if ROUTE.fullmatch(route) and dev.is_onroad() else ""


def segments(dev, route):
  base = Path(dev.log_root())
  return {int(s): p for p in base.glob(route + "--*") if (s := p.name.rsplit("--", 1)[-1]).isdigit()
          and p.is_dir() and not p.is_symlink()}


STALE = 60.  # 초
_locks: dict = {}


def recording(dev, d):
  """이 구간을 아직 쓰는 중인지. 달리는 주행의 잠금은 항상 믿는다.

  전원이 갑자기 끊기면 잠금 파일이 남는데, 지워 주던 순정 업로더가 준파일럿에서는 꺼져 있다.
  그래서 지난 주행은 60초 동안 폴더가 그대로면 끝난 것으로 본다. 벽시계는 부팅 뒤 튀므로 쓰지 않는다.
  """
  if not any(d.glob("*.lock")):
    _locks.pop(str(d), None)
    return False
  if d.name.rsplit("--", 1)[0] == current(dev):
    _locks.pop(str(d), None)
    return True
  sig = tuple(sorted((p.name, (s := p.stat()).st_size, s.st_mtime_ns) for p in d.iterdir()))
  now = time.monotonic()
  seen = _locks.get(str(d))
  if seen is None or seen[0] != sig:
    _locks[str(d)] = (sig, now)
    return True
  return now - seen[1] < STALE


def prune(base, active):
  files = sorted((p for p in base.glob("*/*.jpa") if p.is_file()), key=lambda p: p.stat().st_mtime)
  size = sum(p.stat().st_size for p in files)
  for p in files:
    if size <= LIMIT - 2 * 1024**2:
      break
    if p.parent.name != active:
      if not (p.parent / "phone.complete").exists() and any(p.parent.glob("phone-*.sent")):
        continue
      size -= p.stat().st_size
      p.unlink()
  return size < LIMIT and shutil.disk_usage(base).free > RESERVE


def preserve(dev, folder):
  """Pin the logger's own inode, including the remainder of a segment still being written."""
  if (folder / "phone.complete").exists():
    return
  if not folder.is_dir() or folder.is_symlink() or not ROUTE.fullmatch(folder.name):
    return
  wanted = set()
  for p in folder.glob("*.event"):
    if not p.is_symlink():
      n = int(p.name.split("-")[0])
      wanted.update(range(max(0, n - 1), n + 2))
  if not wanted:
    return
  dirs = segments(dev, folder.name)
  dest = folder / "road"
  dest.mkdir(mode=0o700, exist_ok=True)
  if dest.is_symlink():
    raise ValueError("보존 경로 오류")
  used = sum(p.stat().st_size for p in root().glob("*/road/*") if p.is_file())
  for n in sorted(wanted & dirs.keys()):
    for name in ROAD:
      src, target = dirs[n] / name, dest / f"{n:05d}_{name}"
      if target.exists() or not src.is_file() or src.is_symlink():
        continue
      size = src.stat().st_size
      if used + size > VIDEO_LIMIT or shutil.disk_usage(dest).free < RESERVE + size:
        raise OSError("영상 보존 공간 부족")
      try:
        os.link(src, target)
      except FileExistsError:
        continue
      except OSError:
        # Some devices place the logger on another volume. Copy only closed files offroad.
        if dev.is_onroad() or recording(dev, dirs[n]):
          continue
        tmp = target.with_suffix(".partial")
        try:
          shutil.copyfile(src, tmp)
          if tmp.stat().st_size != size:
            raise OSError("원본 크기 변경")
          tmp.replace(target)
        finally:
          tmp.unlink(missing_ok=True)
      used += size


class Archive:
  def __init__(self, dev):
    self.dev = dev
    self.state = "기록 대기"
    self.frames = self.gaps = 0
    self.route = ""
    self.path = None
    self.last = 0
    self.checked = 0.
    self.enabled = False
    self.writing = False
    self.models = {}
    self.controls = {}
    self.event_route = ""
    self.video_status = "이상 구간 대기"

  def ingest(self, data, now):
    # Join by camera EOF, independent of delivery order. Do not substitute a nearby frame.
    if len(data) == MODEL_SIZE:
      self.models[PREFIX.unpack_from(data)[3]] = (data, now)
    elif len(data) == CONTROL.size + 8:
      self.controls[struct.unpack_from("<Q", data)[0]] = data[8:]
    while len(self.controls) > 20:
      self.controls.pop(next(iter(self.controls)))
    while self.models:
      stamp = next(iter(self.models))
      packet, start = self.models[stamp]
      if stamp not in self.controls and now - start < .25 and len(self.models) < 10:
        break
      self.models.pop(stamp)
      self.receive(packet + self.controls.pop(stamp, MISSING), now)

  def mark(self, kind):
    if kind not in EVENTS:
      return
    try:
      route = current(self.dev)
      if not route or not settings()["record"]:
        return
      dirs = segments(self.dev, route)
      if not dirs:
        self.state = "원본 영상 구간을 찾을 수 없음"
        return
      seg = max(dirs)
      dest = root() / route
      dest.mkdir(exist_ok=True)
      name = dest / f"{seg:05d}-{kind}.event"
      if not name.exists():
        obj = {"segment": seg, "kind": kind, "mono_ns": time.monotonic_ns(), "time": time.time()}
        with name.open("x", encoding="utf8") as f:
          json.dump(obj, f)
      self.event_route = route
      self.video_status = f"{seg}번 구간 전후 보존 중"
    except Exception:
      self.video_status = "이상 구간 기록 실패"

  def pin_events(self):
    while True:
      try:
        route = self.event_route
        if route:
          folder = root() / route
          preserve(self.dev, folder)
          if not self.dev.is_onroad() and route == self.event_route:
            self.event_route = ""
            self.video_status = "보존 처리 종료"
      except Exception:
        self.video_status = "저장 공간 또는 원본 확인 필요"
      time.sleep(3)

  def receive(self, data, now):
    if len(data) != RECORD.itemsize:
      return
    if now >= self.checked:
      self.checked = now + 1
      self.enabled = False
      route = current(self.dev)
      if route != self.route:
        self.route, self.path, self.last = route, None, 0
        self.frames = self.gaps = 0
      self.enabled = bool(route and settings()["record"] and store.get_settings()["shadow_log"])
      if not self.enabled:
        self.state = "기록 꺼짐 또는 경로 대기"
    if not self.enabled:
      return
    seq = PREFIX.unpack_from(data)[0]
    if self.path is None or seq <= self.last or self.frames % 1200 == 0:
      base = root()
      if not prune(base, self.route):
        self.state = "저장 공간 부족"
        self.enabled = False
        return
      dest = base / self.route
      dest.mkdir(exist_ok=True)
      path = dest / f"{time.time_ns()}.jpa"
      header = {"version": 2, "route": self.route, "commit": param(self.dev, "GitCommit"), "model": "driving_supercombo",
                "openpilot": param(self.dev, "Version"), "checkpoint": data[MODEL_SIZE-128:MODEL_SIZE].rstrip(b"\0").decode(),
                "schema": SCHEMA, "record_bytes": RECORD.itemsize, "start_seq": seq}
      with path.open("xb") as f:
        f.write((json.dumps(header) + "\n").encode())
      self.path = path
    if self.last and seq > self.last + 1:
      self.gaps += seq - self.last - 1
    with self.path.open("ab") as f:
      f.write(data)
    self.last = seq
    self.frames += 1
    self.state = "기록 중"

  def listen(self):
    path = Path(endpoint())
    if path.exists() and stat.S_ISSOCK(path.lstat().st_mode):
      path.unlink()
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
      sock.bind(str(path))
      os.chmod(path, 0o600)
      sock.settimeout(2)
      while True:
        try:
          data = sock.recv(RECORD.itemsize + 1)
          self.writing = True
          self.ingest(data, time.monotonic())
        except TimeoutError:
          try:
            self.ingest(b"", time.monotonic())
          except Exception:
            self.state = "기록 종료 오류"
          self.checked = 0
          self.path = None
          self.state = "기록 대기"
        except Exception:
          self.path = None
          self.state = "기록 오류"
          time.sleep(1)
        finally:
          self.writing = False

  def start(self):
    threading.Thread(target=self.pin_events, daemon=True, name="event-preserve").start()
    threading.Thread(target=self.listen, daemon=True, name="ai-record").start()
