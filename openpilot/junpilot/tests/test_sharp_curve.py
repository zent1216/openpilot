import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location("sharp_curve", Path(__file__).parents[1] / "sharp_curve.py")
sc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sc)


class SharpCurveTest(unittest.TestCase):
  def test_needed_angle_from_model_path(self):
    # 반경 15m 헤어핀(20km/h), 축거 3m, 조향비 15 → 약 170도
    v = 20 / 3.6
    a = sc.needed_angle([0.0, 1.0, 2.0, 4.0], [0.0, v / 15, v / 15, 0.0], [v] * 4, 3.0, 15.0)
    self.assertGreater(a, 150)
    self.assertLess(a, 190)
    # 멀리(4초 뒤) 있는 커브는 아직 안 봄
    self.assertEqual(sc.needed_angle([4.0], [1.0], [v], 3.0, 15.0), 0.0)

  def test_warns_once_per_curve_and_rearms_after_straight(self):
    s = sc.SharpCurve()
    dt = 0.01
    shown = [s.update(dt, 150, 6, True, False) for _ in range(500)]
    self.assertTrue(shown[0])
    self.assertFalse(shown[-1])  # 3초 뒤 꺼지고 같은 커브에서 다시 안 울림
    for _ in range(250):
      s.update(dt, 10, 6, True, False)  # 직선 2.5초
    self.assertTrue(s.update(dt, 150, 6, True, False))

  def test_no_warning_with_blinker_fast_or_inactive(self):
    for args in ((150, 6, True, True), (150, 25, True, False), (150, 6, False, False), (90, 6, True, False)):
      self.assertFalse(sc.SharpCurve().update(0.01, *args))


if __name__ == "__main__":
  unittest.main()
