"""두 번째 앞차(leadTwo) 걸러내기.

12/13 주행 로그: 롱컨이 '두 번째 앞차' 때문에 감속한 시간(약 70초)이 진짜 앞차(약 25초)보다 길었고,
세게 밟은 25번이 전부 엉뚱한 두 번째 앞차 때문이었음 (팬텀 브레이크).
- 카메라만으로 추정한 두 번째 앞차: 상대속도가 -14m/s 로 튀는 등 값이 불안정
- 첫 번째 앞차보다 가까운 두 번째 앞차: 옆 차선 차 (56/145번)
- 끼어들기 신호의 거리가 2.8m: 앞이 아니라 옆에 나란히 있는 차
"""

CUTIN_MIN_DIST = 8.0      # m, 끼어드는 차가 이보다 가까우면 옆에 나란히 있는 차로 봄
BEHIND_MARGIN = 5.0       # m, 두 번째 앞차는 첫 번째보다 최소 이만큼 멀어야 함
SAME_LANE_LAT = 1.5       # m, 첫 번째 앞차와 옆 위치 차이가 이보다 크면 다른 차선
CUTIN_TRACK_ID = -2


def cutin_ok(cut_v: float, cut_d: float) -> bool:
  return cut_v > 0.0 and cut_d >= CUTIN_MIN_DIST


def lead_two_ok(one, two) -> bool:
  """two/one: radarState LeadData (또는 같은 키를 가진 dict). 쓸 만한 두 번째 앞차면 True."""
  g = (lambda o, k, d=0.0: o.get(k, d)) if isinstance(two, dict) else (lambda o, k, d=0.0: getattr(o, k, d))
  h = (lambda o, k, d=0.0: o.get(k, d)) if isinstance(one, dict) else (lambda o, k, d=0.0: getattr(o, k, d))
  if not g(two, "present", False):
    return False
  tid = int(g(two, "radarTrackId", -1))
  if tid == CUTIN_TRACK_ID:
    return float(g(two, "dRel")) >= CUTIN_MIN_DIST
  if tid < 0:
    return False  # 카메라 추정만 있는 두 번째 앞차는 쓰지 않음
  if h(one, "present", False):
    if float(g(two, "dRel")) < float(h(one, "dRel")) + BEHIND_MARGIN:
      return False
    if abs(float(g(two, "yRel")) - float(h(one, "yRel"))) > SAME_LANE_LAT:
      return False
  return True
