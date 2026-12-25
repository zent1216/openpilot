"""Small-model telemetry. No control inputs are modified. One-way, nonblocking IPC."""
import math
import os
import socket
import struct

import numpy as np

from openpilot.junpilot import store

# Little endian. The header on disk describes the exact wire layout.
SIGNALS = ("vEgo aEgo steeringAngleDeg steeringTorque steeringPressed gasPressed brakePressed "
           "leftBlinker rightBlinker latActive longActive curvature desiredCurvature desiredAcceleration "
           "leftY rightY leftProb rightProb leftStd rightStd laneChangeState carValid controlValid "
           "steeringRateDeg leftY8 rightY8 heightEnabled").split()
CONTROL_FIELDS = ("curvatureBefore curvatureAfter steeringBeforeDeg steeringAfterDeg yawRateDevice "
                  "controlActive motionValid angleControl").split()
SCHEMA = [
  ("sequence", "<u4"), ("frame", "<u4"), ("wide_frame", "<u4"), ("eof_ns", "<u8"),
  ("car_ns", "<u8"), ("control_ns", "<u8"), ("feature", "<f2", 512), ("desire", "<f4", 8),
  ("traffic_convention", "<f4", 2), ("action_t", "<f4", 2), ("action", "<f4", 4),
  *((key, "<f4") for key in SIGNALS),
  ("checkpoint", "S128"), ("motion_ns", "<u8"), *((key, "<f4") for key in CONTROL_FIELDS), ("matched", "u1"),
]
RECORD = np.dtype(SCHEMA)
PREFIX = struct.Struct("<IIIQQQ")
VALUES = struct.Struct(f"<{len(SIGNALS)}f")
CONTROL = struct.Struct(f"<Q{len(CONTROL_FIELDS)}fB")
MODEL_SIZE = RECORD.itemsize - CONTROL.size
MISSING = CONTROL.pack(0, *([math.nan] * len(CONTROL_FIELDS)), 0)


def endpoint():
  return os.path.join(store.data_dir(), "policy.sock")


def pack(seq, main, wide, model, output, sm, msg, height):
  cs, cc = sm["carState"], sm["carControl"]
  times = sm.logMonoTime
  header = PREFIX.pack(seq, main.frame_id, wide.frame_id, main.timestamp_eof, times["carState"], times["carControl"])
  signals = VALUES.pack(cs.vEgo, cs.aEgo, cs.steeringAngleDeg, cs.steeringTorque, cs.steeringPressed, cs.gasPressed,
                        cs.brakePressed, cs.leftBlinker, cs.rightBlinker, cc.latActive, cc.longActive,
                        sm["controlsState"].curvature, msg.action.desiredCurvature, msg.action.desiredAcceleration,
                        msg.laneLines[1].y[0], msg.laneLines[2].y[0], msg.laneLineProbs[1], msg.laneLineProbs[2],
                        msg.laneLineStds[1], msg.laneLineStds[2], msg.meta.laneChangeState.raw,
                        sm.valid["carState"], sm.valid["carControl"], cs.steeringRateDeg,
                        msg.laneLines[1].y[8], msg.laneLines[2].y[8], height)
  # Capture the actual pulse after edge detection, not the raw desire state.
  return b"".join((header, output["hidden_state"].reshape(512).astype("<f2").tobytes(),
                   np.asarray(model.npy["desire"], dtype="<f4").reshape(8).tobytes(),
                   np.asarray(model.npy["traffic_convention"], dtype="<f4").reshape(2).tobytes(),
                   np.asarray(model.npy["action_t"], dtype="<f4").reshape(2).tobytes(), output["action"].reshape(4).astype("<f4", copy=False).tobytes(),
                   signals, model.jp_checkpoint.ljust(128, b"\0")))


class Sender:
  def __init__(self):
    self.path = endpoint()
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.sock.setblocking(False)

  def emit(self, data):
    try:
      self.sock.sendto(data, self.path)
    except OSError:
      pass  # No retries or backpressure. The receiver counts sequence gaps.

  def send(self, seq, main, wide, model, output, sm, msg, height):
    if not model.chestnut:
      packet = pack(seq, main, wide, model, output, sm, msg, height)
      if len(packet) == MODEL_SIZE:
        self.emit(packet)

  def steering(self, sm, vm, cc, before, angle_control):
    stamp = sm["modelV2"].timestampEof
    if not stamp or stamp == getattr(self, "last_stamp", None):
      return
    self.last_stamp = stamp
    cs, lp = sm["carState"], sm["vehicleParameters"]
    angle = math.nan
    if angle_control:
      angle = (math.degrees(vm.get_steer_from_curvature(-before, cs.vEgo, lp.roll)) + lp.angleOffsetDeg
               if cc.latActive else cs.steeringAngleDeg)
    self.emit(struct.pack("<Q", stamp) + CONTROL.pack(sm.logMonoTime["deviceMotion"], before, cc.actuators.curvature,
              angle, cc.actuators.steeringAngleDeg if angle_control else math.nan, sm["deviceMotion"].angularVelocityDevice.z,
              cc.latActive, sm.valid["deviceMotion"] and sm["deviceMotion"].angularVelocityDevice.valid, angle_control, 1))
