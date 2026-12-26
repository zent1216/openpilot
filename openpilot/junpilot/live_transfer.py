"""Phone protocol 2. Acknowledgements belong to one paired phone and survive a power cut."""
import hashlib
import json
import os
import threading
import time

from openpilot.junpilot.ai_archive import ROAD, ROUTE, current, recording, root, segments

BLOCK = 4 * 1024**2
LOG_BLOCK = 256 * 1024


def low_priority():
  if hasattr(os, "setpriority") and hasattr(os, "PRIO_PROCESS"):
    try:
      os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 15)
    except OSError:
      pass


def candidates(dev, folder, active, writer):
  """Expose append-only prefixes. Never seal the active segment, including links to it."""
  for p in sorted(folder.glob("*.jpa")):
    if p.stem.isdigit() and not p.is_symlink():
      yield p.name, p, writer == p or (active and writer is None)
  dirs = segments(dev, folder.name)
  wanted = set()
  for p in sorted(folder.glob("*.event")):
    if p.is_symlink():
      continue
    n = int(json.loads(p.read_text(encoding="utf8"))["segment"])
    wanted.update(range(max(0, n - 1), n + 2))
    yield p.name, p, False
  for n in sorted(wanted):
    d = dirs.get(n)
    growing = (active and n == max(dirs, default=-1)) or bool(d and recording(dev, d))
    for filename in ROAD:
      name = f"{n:05d}_{filename}"
      path = folder / "road" / name
      if path.parent.is_symlink():
        raise ValueError("unsafe archive")
      if not path.exists() and d:
        path = d / filename
      yield name, path, growing


def read_ledger(path):
  done = {}
  if path.exists():
    for row in path.read_text().splitlines():
      key, sep, digest = row.partition("/")
      if sep and len(digest) == 64:
        done[key] = digest
  return done


def sync_ack(ledger, key):
  # Append a separator first so a torn tail cannot swallow the next acknowledgement.
  with ledger.open("a", encoding="ascii") as f:
    f.write("\n" + key.split("/", 1)[1] + "\n")
    f.flush()
    os.fsync(f.fileno())


def next_live(tx, identity):
  low_priority()
  driving = tx.dev.is_onroad()
  route = current(tx.dev)
  if driving:
    if not route or not tx.healthy():
      tx.message = "주행 부하 또는 상태 확인 대기"
      return
    base = root()
    folders = [base / route]
    # A reboot may start a different route. Resume outstanding files on the same phone.
    folders.extend(p for p in base.iterdir() if p.name != route and (p / ("phone-" + identity + ".sent")).exists()
                   and not (p / "phone.complete").exists())
  else:
    folders = sorted(root().iterdir(), key=lambda p: p.stat().st_mtime, reverse=True)
  for folder in folders:
    if not folder.is_dir() or folder.is_symlink() or not ROUTE.fullmatch(folder.name):
      continue
    if (folder / "received.sent").exists():
      continue  # Never mix legacy acknowledgements with a live transfer.
    ledger = folder / ("phone-" + identity + ".sent")
    if (folder / "phone.complete").exists():
      continue
    done = read_ledger(ledger)
    if "complete.json" in done:
      release(folder)
      continue
    def emit(name, data):
      key = folder.name + "/" + name + "/" + hashlib.sha256(data).hexdigest()
      tx.live_pending = (key, ledger)
      return key, data

    manifest = {"route": folder.name, "version": 2, "parts": {}, "missing": []}
    busy = driving or tx.archive.writing or tx.archive.path is not None
    for name, path, growing in candidates(tx.dev, folder, driving and folder.name == route, tx.archive.path):
      if growing:
        busy = True
      if path.is_symlink() or not path.is_file() or not path.stat().st_size:
        if any(k.startswith(name + ".jp") for k in done):
          busy = True
          tx.message = "일부 수신한 원본 확인 대기"
        manifest["missing"].append(name)
        continue
      size = path.stat().st_size
      manifest["parts"][name] = {"size": size, "parts": [name]}
      if name + ".seal" in done:
        continue
      step = LOG_BLOCK if name.endswith(".jpa") else BLOCK
      hashes = []
      for i, pos in enumerate(range(0, size, step)):
        length = min(step, size - pos)
        if growing and length < step:
          break
        part = f"{name}.jp{i:06d}"
        if part not in done:
          with path.open("rb") as f:
            f.seek(pos)
            data = f.read(length)
          if len(data) != length:
            return
          return emit(part, data)
        hashes.append(done[part])
      if not growing:
        return emit(name + ".seal", json.dumps({"size": size, "sha256": hashes}).encode())
    if not busy and manifest["parts"] and not tx.dev.is_onroad() and not tx.archive.writing:
      return emit("complete.json", json.dumps(manifest, sort_keys=True).encode())


def release(folder):
  (folder / "phone.complete").touch()
  pins = folder / "road"
  if pins.is_dir() and not pins.is_symlink():
    for p in pins.iterdir():
      if p.name.partition("_")[0].isdigit() and p.name.partition("_")[2] in ROAD:
        p.unlink(missing_ok=True)


def phone_live(tx, identity, ack):
  if ack is not None:
    low_priority()
    if not tx.live_pending or tx.live_pending[0] != ack or tx.live_pending[1].name != "phone-" + identity + ".sent":
      raise ValueError("조각 다시 요청 필요")
    _, ledger = tx.live_pending
    sync_ack(ledger, ack)
    tx.live_pending = None
    tx.sent += 1
    if ack.split("/")[1] == "complete.json":
      release(ledger.parent)
    tx.message = "휴대폰 저장 확인"
    return
  return next_live(tx, identity)
