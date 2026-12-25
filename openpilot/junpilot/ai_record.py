"""Small-model telemetry. No control inputs are modified. One-way, nonblocking IPC."""
import os
import socket
import struct

import numpy as np

from openpilot.junpilot import store

# Little endian. The header on disk describes the exact wire layout.
SIGNALS = ("vEgo aEgo steeringAngleDeg steeringTorque steeringPressed gasPressed brakePressed "
           "leftBlinker rightBlinker latActive longActive curvature desiredCurvature desiredAcceleration "
           "leftY rightY leftProb rightProb leftStd rightStd laneChangeState carValid controlValid "
           "steeringRateDeg").split()
SCHEMA = [
  ("sequence", "<u4"), ("frame", "<u4"), ("wide_frame", "<u4"), ("eof_ns", "<u8"),
  ("car_ns", "<u8"), ("control_ns", "<u8"), ("feature", "<f2", 512), ("desire", "<f4", 8),
  ("traffic_convention", "<f4", 2), ("action_t", "<f4", 2), ("action", "<f4", 4),
  *((key, "<f4") for key in SIGNALS),
]
RECORD = np.dtype(SCHEMA)
PREFIX = struct.Struct("<IIIQQQ")
VALUES = struct.Struct(f"<{len(SIGNALS)}f")


def endpoint():
  return os.path.join(store.data_dir(), "policy.sock")


def pack(seq, main, wide, model, output, sm, msg):
  cs, cc = sm["carState"], sm["carControl"]
  times = sm.logMonoTime
  header = PREFIX.pack(seq, main.frame_id, wide.frame_id, main.timestamp_eof, times["carState"], times["carControl"])
  signals = VALUES.pack(cs.vEgo, cs.aEgo, cs.steeringAngleDeg, cs.steeringTorque, cs.steeringPressed, cs.gasPressed,
                        cs.brakePressed, cs.leftBlinker, cs.rightBlinker, cc.latActive, cc.longActive,
                        sm["controlsState"].curvature, msg.action.desiredCurvature, msg.action.desiredAcceleration,
                        msg.laneLines[1].y[0], msg.laneLines[2].y[0], msg.laneLineProbs[1], msg.laneLineProbs[2],
                        msg.laneLineStds[1], msg.laneLineStds[2], msg.laneChangeState.raw,
                        sm.valid["carState"], sm.valid["carControl"], cs.steeringRateDeg)
  # Capture the actual pulse after edge detection, not the raw desire state.
  return b"".join((header, output["hidden_state"].reshape(512).astype("<f2").tobytes(),
                   model.npy["desire"].reshape(8).tobytes(), model.npy["traffic_convention"].reshape(2).tobytes(),
                   model.npy["action_t"].reshape(2).tobytes(), output["action"].reshape(4).astype("<f4", copy=False).tobytes(),
                   signals))


class Sender:
  def __init__(self):
    self.path = endpoint()
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.sock.setblocking(False)

  def send(self, seq, main, wide, model, output, sm, msg):
    if not model.chestnut:
      packet = pack(seq, main, wide, model, output, sm, msg)
      if len(packet) == RECORD.itemsize:
        self.sock.sendto(packet, self.path)
