"""준파일럿 (넥스트): 정지선 앞에 서기.

1.0 모델은 앞차 없이 빨간불·정지선에 설 때 끝까지 줄이지 않고 감속을 풀어 버린다.
12/27 01:49 (50km/h → 정지): 4km/h까지 줄인 뒤 5초 동안 1~2km/h로 2.2m를 더 기어감. 01:43은 8km/h에서 감속이 풀려 운전자가 밟음.
12/22 로그에서도 모델이 멈추겠다고 계획한 자리보다 실제로는 2~4m 더 갔다.

하는 일 (모델이 스스로 멈추려 할 때만, 더 줄이는 쪽으로만):
1) 다가갈 때: 모델이 계획한 정지 자리에 맞춰 서는 데 필요한 감속보다 덜 밟고 있으면 그만큼 채운다.
   모델 값보다 0.5m/s² 넘게 더 밟지 않고, 다 합쳐 2.2m/s²를 넘지 않는다.
2) 마지막 10km/h 아래: 감속이 풀려 기어가지 않게 부드러운 최소 감속(1.0 → 0.35m/s²)을 유지해 끝까지 선다.
앞차가 가까우면(앞차 뒤에 서는 상황) 쓰지 않는다. 모델이 다시 가려고 하면 바로 놓는다.
"""
import math

MARGIN = 1.0            # m, 계획한 자리보다 이만큼 앞에 서도록
APPROACH_V = (2.5, 17.0)  # m/s (9~61km/h)
STOP_D = (1.5, 80.0)    # m, 믿는 정지 계획 거리
MODEL_ON = -0.3         # m/s², 모델이 이만큼은 줄이고 있어야
HOLD = 0.5              # 초, 정지 계획이 이어진 시간
EXTRA_MAX = 0.5         # m/s², 모델보다 더 밟는 양 (다가갈 때)
A_MIN = -2.2
FINISH_V = 2.8          # m/s (10km/h)
FLOOR = ((0.0, 0.35), (0.5, 0.5), (2.0, 0.9), (2.8, 1.0))  # 속도 → 최소 감속
FAR = 3.0               # m, 모델이 이보다 더 앞에 서려고 하면 기어가는 게 맞으므로 두기
ARM_V, ARM_T = 4.0, 12.0  # 달리다 멈추는 중일 때만 (정체에서 살살 가는 것 제외)
CRAWL_V, CRAWL_T = 1.0, 1.5  # 이 속도(3.6km/h) 아래로 이만큼(초) 기어가면 계획이 더 앞이어도 세움
LEAD_MARGIN = 15.0      # m
RATE_UP, RATE_DOWN = 0.8, 2.5   # m/s³, 더 밟는 양이 바뀌는 속도


def _floor(v: float) -> float:
  for (x0, y0), (x1, y1) in zip(FLOOR, FLOOR[1:], strict=False):
    if v <= x1:
      return y0 + (y1 - y0) * (max(v, x0) - x0) / (x1 - x0)
  return FLOOR[-1][1]


class StopFinish:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stop_t = 0.0      # 정지 계획이 이어진 시간
    self.armed = 0.0       # 달리다 멈추는 중으로 보는 남은 시간
    self.crawl_t = 0.0     # 아주 느리게 기어간 시간
    self.extra = 0.0       # 지금 더 밟는 양 (m/s², 0 이상)

  def update(self, dt: float, v: float, a_cmd: float, a_model: float, stop_d: float | None,
             lead: bool, lead_d: float, enabled: bool) -> float:
    """더 줄인 목표 가속도. a_cmd보다 커지는 일은 없다."""
    if not enabled or not all(math.isfinite(z) for z in (v, a_cmd, a_model)):
      self.reset()
      return a_cmd
    if stop_d is not None and not math.isfinite(stop_d):
      stop_d = None
    if (lead and lead_d < (stop_d or 0.0) + LEAD_MARGIN) or a_model >= 0.0:
      self.reset()
      return a_cmd
    planned = stop_d is not None and stop_d < STOP_D[1] and a_model <= MODEL_ON
    self.stop_t = self.stop_t + dt if planned else 0.0
    self.armed = ARM_T if planned and v > ARM_V and self.stop_t >= HOLD else max(self.armed - dt, 0.0)

    self.crawl_t = self.crawl_t + dt if 0.05 < v < CRAWL_V else 0.0

    want = 0.0
    if self.armed > 0.0:
      if APPROACH_V[0] <= v <= APPROACH_V[1] and self.stop_t >= HOLD and stop_d >= STOP_D[0]:
        need = v * v / (2.0 * max(stop_d - MARGIN, 1.0))
        want = min(need, -a_model + EXTRA_MAX, -A_MIN)
      if v <= FINISH_V:
        floor = _floor(v)
        if stop_d is None or stop_d <= v * v / (2.0 * floor) + FAR or self.crawl_t >= CRAWL_T:
          want = max(want, floor)
    target = max(want + a_cmd, 0.0) if want > 0.0 else 0.0   # 멈추는 중이 아니면 가속도 건드리지 않음
    step = min(max(target - self.extra, -RATE_DOWN * dt), RATE_UP * dt)
    self.extra = max(self.extra + step, 0.0)
    return min(a_cmd, max(a_cmd - self.extra, A_MIN))
