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


def prune(base, active):
  files = sorted((p for p in base.glob("*/*") if p.is_file()), key=lambda p: p.stat().st_mtime)
  size = sum(p.stat().st_size for p in files)
  for p in files:
    if size <= LIMIT - 2 * 1024**2:
      break
    if p.parent.name != active and p.suffix in (".jpa", ".event", ".sent"):
      size -= p.stat().st_size
      p.unlink()
  return size < LIMIT and shutil.disk_usage(base).free > RESERVE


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
      if not route or settings()["mode"] == "off":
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
        name.write_text(json.dumps(obj), encoding="utf8")
    except Exception:
      self.state = "이상 구간 기록 실패"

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
    threading.Thread(target=self.listen, daemon=True, name="ai-record").start()
