from openpilot.junpilot.ambient import Ambient, darkness


def test_darkness_matches_12_15_logs():
  assert darkness(0.15, 1.0) == 0.0        # 밝은 낮
  assert darkness(10.0, 1.0) == 1.0        # 낮의 터널
  assert darkness(15.0, 1.5) == 1.0        # 밤
  assert 0.2 < darkness(2.5, 1.0) < 0.6    # 흐린 날·어스름은 중간


def test_tunnel_follows_within_seconds_and_unknown_when_stale():
  a = Ambient()
  t = 0.0
  for _ in range(20):
    t += 0.1
    a.update(t, 0.15, 1.0)
  assert a.get(t) == 0.0
  for _ in range(30):  # 터널 3초
    t += 0.1
    a.update(t, 10.0, 1.0)
  assert a.get(t) > 0.8
  assert a.get(t + 5.0) == -1.0
