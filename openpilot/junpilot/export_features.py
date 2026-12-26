"""Convert contiguous .jpa frames to the F/A/X layout used by feat2.py and train2.py.

Use one route per invocation. Never split a route between training and evaluation.
"""
import json
from pathlib import Path
import re

import numpy as np

from openpilot.junpilot.ai_record import RECORD


def read(path):
  with Path(path).open("rb") as f:
    h = json.loads(f.readline(16384))
    dtype = np.dtype([tuple(s) for s in h["schema"]])
    if h["version"] != 2 or dtype != RECORD:
      raise ValueError("unexpected recording schema")
    data = f.read()
  # 전원이 끊기면 마지막 프레임이 잘릴 수 있다. 그 한 프레임만 버린다.
  return h, np.frombuffer(data, dtype=RECORD, count=len(data) // RECORD.itemsize)


def arrays(r):
  x = np.column_stack((r["eof_ns"] / 1e9, r["vEgo"], r["steeringAngleDeg"], r["steeringPressed"],
                       np.maximum(r["leftBlinker"], r["rightBlinker"]), r["latActive"], r["longActive"],
                       r["yawRateDevice"], r["leftY"], r["rightY"], r["leftProb"], r["rightProb"],
                       r["leftY8"], r["rightY8"], r["aEgo"], r["steeringTorque"]))
  return dict(F=r["feature"].astype(np.float32), A=np.column_stack((r["action"], r["action_t"])), X=x,
              desire=r["desire"], traffic_convention=r["traffic_convention"], before=r["steeringBeforeDeg"],
              after=r["steeringAfterDeg"], height=r["heightEnabled"], checkpoint=r["checkpoint"])


def runs(r):
  valid = (r["matched"] == 1) & (r["motionValid"] == 1) & (r["carValid"] == 1) & (r["controlValid"] == 1)
  valid &= np.isfinite(r["feature"]).all(axis=1) & np.isfinite(r["yawRateDevice"])
  for k in ("motion_ns", "car_ns", "control_ns"):
    valid &= np.abs(r[k].astype(np.int64) - r["eof_ns"].astype(np.int64)) < 200_000_000
  gaps = (np.diff(r["sequence"].astype(np.int64)) != 1) | (np.diff(r["eof_ns"]) > 100_000_000)
  gaps |= (r["checkpoint"][1:] != r["checkpoint"][:-1]) | (np.diff(r["heightEnabled"]) != 0)
  for part in np.split(r, np.flatnonzero(gaps | ~valid[1:] | ~valid[:-1]) + 1):
    if len(part) >= 133:
      yield part


def export_route(source, target, group):
  # train2.py reads f[2:4] for the held-out group and special-cases the string "22".
  if not re.fullmatch("[A-Z][A-Z0-9]", group):
    raise ValueError("use one distinct two-character group per route, e.g. A0")
  chunks = [read(p) for p in sorted(source.glob("*.jpa"))]
  if len({(h["route"], h["commit"]) for h, _ in chunks}) != 1:
    raise ValueError("expected one route and build")
  target.mkdir(parents=True, exist_ok=True)
  if any(target.glob(f"g_{group}_*.npz")):
    raise ValueError("group already in use")
  if any(target.glob(f"g_*_{source.name}.npz")):
    raise ValueError("route already exported")
  for i, frames in enumerate(runs(np.concatenate([r for _, r in chunks]))):
    with (target / f"g_{group}_{i:03d}_{source.name}.npz").open("xb") as f:
      np.savez(f, **arrays(frames))


if __name__ == "__main__":
  import sys
  export_route(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
