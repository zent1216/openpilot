from openpilot.junpilot import cluster_test
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_TEST_STEPS


def test_steps_and_stop_when_moving(tmp_path, monkeypatch):
  monkeypatch.setattr(cluster_test, "PATH", str(tmp_path / "ct.json"))
  cluster_test._cache.update(t=0.0, start=None)
  assert cluster_test.current_step(0.0) == 0
  assert cluster_test.step_at(100.0, 100.0) == 1
  assert cluster_test.step_at(100.0, 106.5) == 3
  assert cluster_test.step_at(100.0, 100.0 + 3.0 * len(CLUSTER_TEST_STEPS) + 0.1) == 0
  cluster_test.start()
  cluster_test._cache["t"] = 0.0
  assert cluster_test.current_step(0.0) == 1
  st = cluster_test.status()
  assert st["running"] and st["step"] == 1 and st["label"] == "왼쪽 차선 칸 1"
  assert cluster_test.current_step(5.0) == 0  # 움직이면 끝
  assert not cluster_test.status()["running"]
