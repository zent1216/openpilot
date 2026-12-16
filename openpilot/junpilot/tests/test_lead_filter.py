from openpilot.junpilot.lead_filter import cutin_ok, lead_two_ok


def L(present=True, d=40.0, y=0.0, tid=5):
  return {"present": present, "dRel": d, "yRel": y, "radarTrackId": tid}


def test_absent_two():
  assert not lead_two_ok(L(), L(present=False))


def test_vision_only_two_dropped():
  # 12/13 로그: 카메라 추정 두 번째 앞차가 상대속도 -14m/s 로 튀어 세게 감속
  assert not lead_two_ok(L(), L(d=60.0, tid=-1))


def test_two_closer_than_one_dropped():
  # 첫 앞차보다 가까운 '두 번째 앞차' = 옆 차선 차
  assert not lead_two_ok(L(d=74.0), L(d=69.0, tid=7))
  assert not lead_two_ok(L(d=40.0), L(d=43.0, tid=7))


def test_other_lane_dropped():
  assert not lead_two_ok(L(d=30.0, y=0.0), L(d=60.0, y=3.2, tid=7))


def test_real_second_car_kept():
  assert lead_two_ok(L(d=30.0, y=0.2), L(d=55.0, y=-0.3, tid=7))
  assert lead_two_ok(L(present=False), L(d=55.0, tid=7))


def test_cutin_alongside_dropped():
  # 08:52:30: 옆에 나란히 있는 차가 2.8m 앞 끼어들기로 잡힘
  assert not cutin_ok(13.0, 2.8)
  assert not lead_two_ok(L(d=46.0), L(d=2.8, tid=-2))
  assert cutin_ok(13.0, 15.0)
  assert lead_two_ok(L(d=46.0), L(d=15.0, tid=-2))
  assert not cutin_ok(0.0, 15.0)
