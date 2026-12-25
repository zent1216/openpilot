"""Convert contiguous .jpa frames to the F/A/X layout used by feat2.py and train2.py.

Use one route per invocation. Never split a route between training and evaluation.
"""
import json
from pathlib import Path

import numpy as np

from openpilot.junpilot.ai_record import RECORD


def read(path):
  with Path(path).open("rb") as f:
    h = json.loads(f.readline(16384))
    dtype = np.dtype([tuple(s) for s in h["schema"]])
    if h["version"] != 2 or dtype != RECORD:
      raise ValueError("unexpected recording schema")
    data = f.read()
  if len(data) % RECORD.itemsize:
    raise ValueError("incomplete frame")
  return h, np.frombuffer(data, dtype=RECORD)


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


if __name__ == "__main__":
  import sys
  source, target = map(Path, sys.argv[1:])
  chunks = [read(p) for p in sorted(source.glob("*.jpa"))]
  if len({(h["route"], h["commit"]) for h, _ in chunks}) != 1:
    raise ValueError("expected one route and build")
  target.mkdir(parents=True, exist_ok=True)
  for i, frames in enumerate(runs(np.concatenate([r for _, r in chunks]))):
    with (target / f"g_{source.name}_{i:04d}.npz").open("xb") as f:
      np.savez(f, **arrays(frames))
