from openpilot.cereal import log
from openpilot.junpilot import collector


def test_snapshot_from_real_schema():
  """실제 메시지 구조로 snapshot_from이 돌아야 함 (예전에 없는 필드(leadOne.status)를 읽다가 수집이 통째로 멈춰
  주행 리포트·P/N 판단이 안 됐음)."""
  sm = {}
  for w in ('carState', 'selfdriveState', 'radarState', 'carControl', 'modelV2', 'deviceState'):
    ev = log.Event.new_message()
    ev.init(w)
    sm[w] = getattr(ev, w)
  s = collector.snapshot_from(sm, {})
  assert collector.state_json(s)["lead"] is False


def test_live_gate_schema():
  class Messages(dict):
    alive = {"deviceState": True, "modelV2": True}
    valid = {"modelV2": True}
  device, model = log.Event.new_message(), log.Event.new_message()
  sm = Messages(deviceState=device.init("deviceState"), modelV2=model.init("modelV2"))
  assert collector.live_transfer_healthy(sm)
  sm["deviceState"].thermalStatus = "overheated"
  assert not collector.live_transfer_healthy(sm)
  sm["deviceState"].thermalStatus = "ok"
  sm["modelV2"].frameDropPerc = 3
  assert not collector.live_transfer_healthy(sm)


def test_display_lane(monkeypatch):
  """양옆 여유: 왼쪽으로 치우치면 왼쪽 값이 작아야 하고, 안 보이는 차선은 빠져야 함."""
  class Messages(dict):
    seen = alive = valid = {"modelV2": True}
    logMonoTime = {"modelV2": int(10e9)}

  def lane(left, right, probs=(0.9, 0.9), scale=1.0, now=10.1):
    monkeypatch.setattr(collector, "_view_scale", lambda: scale)
    md = log.Event.new_message().init("modelV2")
    ls = md.init("laneLines", 4)
    ls[1].y, ls[2].y = [left], [right]
    md.laneLineProbs = [0.1, *probs, 0.1]
    return collector.display_lane(Messages(modelV2=md), now)

  assert lane(-1.6, 1.6) == {"display_lane_l": 65, "display_lane_r": 65}
  near_left = lane(-1.3, 1.9)
  assert near_left["display_lane_l"] == 35 and near_left["display_lane_r"] == 95
  assert lane(-1.6, 1.6, probs=(0.2, 0.9)) == {"display_lane_r": 65}
  assert lane(-0.5, 2.6)["display_lane_l"] == 0
  assert lane(-1.448, 1.448, scale=0.905) == {"display_lane_l": 65, "display_lane_r": 65}
  assert lane(float("nan"), 1.6) == {"display_lane_r": 65}
  assert lane(-1.6, 1.6, now=20) == {}
