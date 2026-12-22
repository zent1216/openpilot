"""준파일럿 롱컨: 바로 옆(8m 안)에서 우리 차로로 들어오는 차에 부드럽게 감속.

12/22 10:24:17: 오른쪽 SUV가 4m 앞 옆에서 들어왔고 감지기도 잡았지만, 8m보다 가까운 끼어들기는 전부 버려서
(lead_filter.CUTIN_MIN_DIST, 나란히 있는 차 때문에 최대 제동하던 문제) 운전자가 직접 브레이크를 밟음.
앞차로 넣으면(MPC) 거리가 너무 가까워 최대 제동이 나오므로, 여기서는 가속 상한만 돌려준다 (최대 -1.5).

지난 로그에서 8m 안 감지 19번 중 실제로 들어온 건 4번. 가르는 기준:
- 안 들어온 차: 가까운 쪽 끝이 1.9m 밖에 그대로 있음 / 1.6m에서 더 안 다가옴 / 우리보다 훨씬 빨리 지나감
- 들어온 차: 계속 다가와 1.4m 안쪽까지 옴
"""
import math

NEAR_DIST = 8.0         # m, 이보다 멀면 radard가 앞차로 넣어 처리
LAT_IN = 1.4            # m, 옆 차의 가까운 쪽 끝이 이 안이면 들어온 것으로 봄
LAT_COMING = 1.85       # m, 이 안이고
LAT_MOVED = 0.3         # m, 처음 본 위치보다 이만큼 다가왔으면 들어오는 중 (막히는 길에서만: 아래)
COMING_SPEED = 25.0 / 3.6     # m/s, 이보다 빠르면 옆 차로 차가 1.6~2.05m에서 흔들리는 것과 구별이 안 됨 (12/21 주행 028)
FASTER = 10.0 / 3.6     # m/s, 우리보다 이만큼 빠르면 앞질러 가는 차
MIN_ACCEL = -1.5        # m/s^2
GAP_STOP, GAP_T = 2.5, 0.35   # 원하는 최소 거리 = 2.5m + 0.35초
K_GAP, K_SPEED = 0.3, 0.6
JERK_DOWN, JERK_UP = 2.5, 1.5  # m/s^3
RELEASE = 0.5           # m/s^2, 이만큼 풀리면 끝
LOST_TIME = 0.3         # s, 감지가 이만큼 끊기면 다른 차로 봄


class NearCutIn:
  def __init__(self):
    self.lat0 = None    # 이번 차를 본 뒤 가장 바깥 위치
    self.lost_t = 0.0
    self.cap = None

  def update(self, dt: float, v_ego: float, v_cut: float, d_cut: float, lat: float, enabled: bool = True) -> float | None:
    """가속 상한(m/s^2). 제한이 없으면 None."""
    ok = all(math.isfinite(x) for x in (v_ego, v_cut, d_cut, lat))
    seen = enabled and ok and v_cut > 0.0 and 0.0 < d_cut < NEAR_DIST
    want = None
    if seen:
      y = abs(lat)
      self.lost_t = 0.0
      self.lat0 = max(self.lat0 or y, y)
      coming = y <= LAT_IN or (v_ego < COMING_SPEED and y <= LAT_COMING and self.lat0 - y >= LAT_MOVED)
      if coming and v_cut < v_ego + FASTER:
        want = K_GAP * (d_cut - GAP_STOP - GAP_T * v_ego) + K_SPEED * (v_cut - v_ego)
        want = min(max(want, MIN_ACCEL), 0.0)
    else:
      self.lost_t += dt
      if self.lost_t >= LOST_TIME:
        self.lat0 = None
    if not enabled:
      self.cap = None
    elif want is not None:
      cap = self.cap if self.cap is not None else 0.0
      self.cap = max(want, cap - JERK_DOWN * dt) if want < cap else min(want, cap + JERK_UP * dt)
    elif self.cap is not None:
      self.cap += JERK_UP * dt
      if self.cap > RELEASE:
        self.cap = None
    return self.cap
