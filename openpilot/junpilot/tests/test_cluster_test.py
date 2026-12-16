from openpilot.junpilot import cluster_test
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_TEST_STEPS


def test_steps_and_stop_when_moving(tmp_path, monkeypatch):
  monkeypatch.setattr(cluster_test, "PATH", str(tmp_path / "ct.json"))
  cluster_test._cache.update(t=0.0, start=None)
  assert cluster_test.current_step(0.0) == 0
  assert cluster_test.step_at(100.0, 100.0) == 1
  assert cluster_test.step_at(100.0, 108.5) == 3
  assert cluster_test.step_at(100.0, 100.0 + cluster_test.STEP_TIME * len(CLUSTER_TEST_STEPS) + 0.1) == 0
  cluster_test.start()
  cluster_test._cache["t"] = 0.0
  assert cluster_test.current_step(0.0) == 1
  st = cluster_test.status()
  assert st["running"] and st["step"] == 1 and st["label"] == "여러 차선 화면"
  assert cluster_test.current_step(5.0) == 0  # 움직이면 끝
  assert not cluster_test.status()["running"]


def test_every_step_packs():
  # 모든 테스트 단계가 계기판 메시지로 문제없이 만들어지고, 값이 실제로 들어가는지
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import CANParser
  from opendbc.car.hyundai.hyundaicanfd import CanBus, create_ccnc_display
  from opendbc.car.structs import CarControl
  packer = CANPacker("hyundai_canfd_generated")
  parser = CANParser("hyundai_canfd_generated", [("CCNC_0x161", 0)], 0)
  base = dict.fromkeys(parser.vl["CCNC_0x161"], 0)
  base["LANE_ZOOM"] = 1
  hud = CarControl.HUDControl()
  for i, (label, vals) in enumerate(CLUSTER_TEST_STEPS, 1):
    base["COUNTER"] = i % 256
    addr, dat, bus = create_ccnc_display(packer, CanBus(None, fingerprint={0: {}}), base, False, hud, False, False, False, i)
    parser.update([(i * 10**7, [(addr, dat, 0)])])
    for k, v in vals.items():
      assert parser.vl["CCNC_0x161"][k] == v, (label, k)
