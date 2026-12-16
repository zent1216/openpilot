import math
import sys
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.junpilot.device import Device, calibration_info


PITCH = [math.radians(-5.2), math.radians(9.7)]
YAW = [math.radians(-4), math.radians(4)]


def info(pitch=0, yaw=0, status="calibrated", percent=100):
  return calibration_info([0, math.radians(pitch), math.radians(yaw)], status, percent, PITCH, YAW)


class CalibrationTest(unittest.TestCase):
  def test_positive_angles_adjust_up_and_right(self):
    value = info(12, 6)
    self.assertFalse(value["within_limits"])
    self.assertEqual(value["adjustment"]["pitch"]["direction"], "up")
    self.assertEqual(value["adjustment"]["yaw"]["direction"], "right")
    self.assertAlmostEqual(value["adjustment"]["pitch"]["degrees"], 12)

  def test_negative_angles_adjust_down_and_left(self):
    value = info(-8, -6)
    self.assertEqual(value["adjustment"]["pitch"]["direction"], "down")
    self.assertEqual(value["adjustment"]["yaw"]["direction"], "left")

  def test_within_limits_needs_no_adjustment(self):
    value = info(3.2, -1.4)
    self.assertTrue(value["within_limits"])
    self.assertEqual(value["adjustment"], {})

  def test_boundary_is_outside_like_calibrator(self):
    value = calibration_info([0, PITCH[0], 0], "invalid", 100, PITCH, YAW)
    self.assertFalse(value["within_limits"])

  def test_unmeasured_zero_is_waiting(self):
    value = info(status="uncalibrated", percent=0)
    self.assertFalse(value["available"])
    self.assertIsNone(value["angles"])

  def test_partial_calibration_can_show_estimate(self):
    self.assertTrue(info(1, 1, status="uncalibrated", percent=35)["available"])

  def test_nonfinite_and_malformed_angles_are_unavailable(self):
    for rpy in ([0, float("nan"), 0], [0, 0, float("inf")], [], [0, None, 0]):
      with self.subTest(rpy=rpy):
        value = calibration_info(rpy, "calibrated", 100, PITCH, YAW)
        self.assertFalse(value["available"])
        self.assertIsNone(value["angles"])

  def test_runtime_hardware_limits_are_used(self):
    value = calibration_info([0, math.radians(11), 0], "calibrated", 100,
                             [math.radians(-8), math.radians(13)], YAW)
    self.assertTrue(value["within_limits"])

  def test_progress_is_bounded(self):
    self.assertEqual(info(percent=150)["percent"], 100)
    self.assertEqual(info(percent=-20)["percent"], 0)

  def test_live_saved_missing_and_corrupt_values(self):
    cal = SimpleNamespace(rpyCalib=[0, math.radians(2), 0], calStatus="calibrated", calPerc=100)
    def decode(raw):
      if raw != b"saved":
        raise ValueError("corrupt")
      return nullcontext(SimpleNamespace(extrinsicsCalibration=cal))
    modules = {
      "openpilot.selfdrive.locationd.calibrationd": SimpleNamespace(PITCH_LIMITS=PITCH, YAW_LIMITS=YAW),
      "openpilot.cereal": SimpleNamespace(log=SimpleNamespace(Event=SimpleNamespace(from_bytes=decode))),
    }
    device = Device.__new__(Device)
    device.params = SimpleNamespace(get=lambda key: b"saved")
    live = {"rpy": [0, math.radians(1), 0], "status": "recalibrating", "percent": 70, "received_at": 99}
    with patch.dict(sys.modules, modules), patch("openpilot.junpilot.device.time.monotonic", return_value=100):
      value = device.calibration(live)
      self.assertEqual(value["source"], "live")
      self.assertEqual(value["percent"], 70)
      self.assertEqual(value["age"], 1)
      live["received_at"] = 90
      self.assertEqual(device.calibration(live)["source"], "saved")
      device.params = SimpleNamespace(get=lambda key: None)
      self.assertFalse(device.calibration()["available"])
      device.params = SimpleNamespace(get=lambda key: b"corrupt")
      self.assertFalse(device.calibration()["available"])


if __name__ == "__main__":
  unittest.main()
