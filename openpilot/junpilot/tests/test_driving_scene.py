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
                     radarState=NS(leadOne=NS(present=True, yRel=1.25, dRel=12.0)))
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

  def _with_tracks(self, pts, v_ego=25.0):
    sm = Messages()
    sm["carState"] = NS(vEgo=v_ego)
    sm["radarTracks"] = NS(points=[NS(dRel=d, yRel=y, vRel=v) for d, y, v in pts])
    for k in ("radarTracks",):
      sm.logMonoTime[k] = int(100e9); sm.seen[k] = sm.alive[k] = sm.valid[k] = True
    return sm

  def test_side_lane_moving_cars_are_sent_and_clutter_dropped(self):
    sm = self._with_tracks([(20, 3.5, -2), (40, -3.6, 1), (15, 3.4, -25), (12.5, 1.3, 0), (8, 0.2, 0), (90, 3.5, 0), (30, 1.0, 0)])
    tracks = scene_module.scene_json(sm, 100.2)["tracks"]
    # 정지물체·선행차 자신·선행차보다 가까운 같은 차로·먼 것 제외, 선행차 너머 같은 차로 차는 포함
    self.assertEqual(tracks, [[20, 3.5, -2], [30, 1.0, 0], [40, -3.6, 1]])

  def test_no_radar_tracks_means_empty_list(self):
    self.assertEqual(scene_module.scene_json(Messages(), 100.2)["tracks"], [])

