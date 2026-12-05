import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

spec = importlib.util.spec_from_file_location("driving_scene", Path(__file__).parents[1] / "driving_scene.py")
scene_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scene_module)


class Messages(dict):
  def __init__(self):
    line = NS(x=[0, 10, 25, 50], y=[0, 0.5, 2, 5])
    super().__init__(modelV2=NS(position=line, laneLines=[line], laneLineProbs=[0.9]),
                     radarState=NS(leadOne=NS(present=True, yRel=1.25)))
    self.logMonoTime = dict.fromkeys(("carState", "radarState", "modelV2"), int(100e9))
    self.seen = dict.fromkeys(self.logMonoTime, True)
    self.alive = dict.fromkeys(self.logMonoTime, True)
    self.valid = dict.fromkeys(self.logMonoTime, True)


class DrivingSceneTest(unittest.TestCase):
  def test_curved_model_and_radar_are_transmitted(self):
    scene = scene_module.scene_json(Messages(), 100.2)
    self.assertTrue(scene["available"])
    self.assertEqual(scene["path"][-1], [50, 5])
    self.assertEqual(scene["lead_y"], 1.25)
    self.assertEqual(len(scene["lanes"]), 1)

  def test_old_model_cannot_look_like_live_geometry(self):
    sm = Messages()
    sm.logMonoTime["modelV2"] = int(98e9)
    scene = scene_module.scene_json(sm, 100.2)
    self.assertFalse(scene["available"])
    self.assertEqual(scene["path"], [])
    self.assertTrue(scene["radar_valid"])

  def test_radar_and_car_age_are_independent(self):
    sm = Messages()
    sm.logMonoTime["radarState"] = sm.logMonoTime["carState"] = int(98e9)
    scene = scene_module.scene_json(sm, 100.2)
    self.assertTrue(scene["available"])
    self.assertFalse(scene["radar_valid"])
    self.assertFalse(scene["vehicle_valid"])
    self.assertIsNone(scene["lead_y"])

  def test_bad_coordinates_and_unconfident_lanes_are_removed(self):
    sm = Messages()
    sm["modelV2"].position = NS(x=[0, 0, 5, 4, float('nan'), 120], y=[0, 1, 2, 3, 0, 0])
    sm["modelV2"].laneLineProbs = [0.1]
    scene = scene_module.scene_json(sm, 100.2)
    self.assertEqual(scene["path"], [[0, 0], [5, 2]])
    self.assertEqual(scene["lanes"], [])

  def test_invalid_or_future_model_is_unavailable(self):
    for field in ('valid', 'seen', 'alive'):
      sm = Messages()
      getattr(sm, field)['modelV2'] = False
      self.assertFalse(scene_module.scene_json(sm, 100.2)['available'])
    self.assertFalse(scene_module.scene_json(Messages(), 99)['available'])


if __name__ == '__main__':
  unittest.main()
