"""준파일럿 (넥스트): 커브 안쪽 선 지키기.

1.0 모델은 커브에서 안쪽으로 붙는다. 12/17~12/22 로그의 커브 61개 중 16개에서 차 옆면이 안쪽 선에 닿거나 넘었고,
급할수록 심했다 (12/22 10:27 램프: 안쪽 선까지 평균 0.81m, 차 반폭 0.95m, 바깥쪽은 2.7m 남음).
안쪽 선이 또렷한데 너무 가까우면 핸들을 조금 덜 꺾어 바깥으로 옮긴다.

- 커브 바깥쪽으로만 민다. 안쪽으로 더 꺾거나 직선에서 움직이는 일은 없다.
- 바깥쪽 선과 도로 끝 둘 다 자리가 있다고 할 때만. 하나라도 좁으면 줄이거나 하지 않는다.
- 보정은 횡가속도 0.4m/s² 이하, 모델이 요청한 곡률의 25% 이하, 초당 0.3m/s² 이하로만 바뀐다.
- 선이 흐림·깜빡이·차선 변경·운전자 조향·너무 느리거나 빠르면 서서히 0으로 돌아간다.
곡률과 가로 위치는 오파 기준(오른쪽 +).
"""
import math

HALF_WIDTH = 0.95      # m, PV5 폭 1.895m의 절반
REAR_CUT = 4.5         # m², 축거²/2: 뒷바퀴는 앞보다 곡률에 이만큼 곱한 만큼 더 안쪽으로 지나감 (반경 40m에서 11cm)
MARGIN = 0.28          # m, 차 옆면(뒷바퀴)과 안쪽 선 사이 목표 여유 (처음 값)
OUTER_MIN = 1.25       # m, 차 가운데에서 바깥쪽 선·도로 끝까지 최소
OUTER_FULL = 1.55      # m, 이만큼 있으면 보정을 다 씀
CURV_ON = (0.0012, 0.0025)   # 1/m, 이 사이에서 서서히 켜짐 (반경 830m~400m)
SPEED = (5.0, 27.0)    # m/s
MIN_PROB = 0.3         # 안쪽 선 확신도 (12/22 램프 안쪽 선: 0.3~0.6)
MAX_STD = 0.36         # m, 안쪽 선 위치 오차
PREVIEW = 1.2          # s, 지금 옆으로 움직이는 속도로 이만큼 뒤의 여유를 봄 (바깥으로 가는 중이면 일찍 풀어 출렁임 방지)
SLOPE_X = 6.0          # m, 차선 기울기를 재는 거리
KP = 0.8               # (m/s²)/m
A_MAX = 0.4            # m/s²
FRAC_MAX = 0.25
A_RATE = 0.3           # m/s² / s
TAU = 0.3              # s, 위치 평균
TAU_OUT = 0.25         # s, 내보내는 곡률을 한 번 더 다듬음 (저속은 작은 떨림도 핸들 각도로 크게 보임)


def _at(xs, ys, x: float) -> float:
  if len(xs) != len(ys) or len(xs) < 2:
    return math.nan
  if x <= xs[0]:
    return float(ys[0])
  for i in range(1, len(xs)):
    if x <= xs[i]:
      d = xs[i] - xs[i - 1]
      f = (x - xs[i - 1]) / d if d > 0 else 0.0
      return float(ys[i - 1] + f * (ys[i] - ys[i - 1]))
  return float(ys[-1])


class InnerGuard:
  def __init__(self):
    self.margin = MARGIN      # 스스로 배운 값으로 바뀔 수 있음 (inner_learn.py)
    self.reset()

  def reset(self):
    self.acc = 0.0            # 지금 보정 (m/s², 0 이상, 커브 바깥쪽)
    self.side = 0.0           # 보정하는 커브 방향 (+1 오른쪽)
    self.err_f: float | None = None
    self.out = 0.0            # 내보내는 곡률 크기

  def _need(self, v, model_curv, x, left, right, p_left, p_right, std_left, std_right, edge_left, edge_right):
    """필요한 보정 (m/s²). 조건이 안 맞으면 None."""
    right_turn = model_curv > 0
    k = abs(model_curv)
    s = 1.0 if right_turn else -1.0
    inner, outer = (right, left) if right_turn else (left, right)
    prob, std = (p_right, std_right) if right_turn else (p_left, std_left)
    edge = edge_left if right_turn else edge_right
    if prob < MIN_PROB or std > MAX_STD or k < CURV_ON[0]:
      return None
    gap = s * inner[0]                      # 차 가운데 → 안쪽 선
    room = min(-s * outer[0], -s * edge)    # 차 가운데 → 바깥쪽 선·도로 끝 중 가까운 쪽
    # 차선이 차에 대해 기울어진 만큼(커브로 휜 몫은 빼고) 여유가 늘거나 준다
    slope = (s * _at(x, inner, SLOPE_X) - gap) / SLOPE_X - 0.5 * k * SLOPE_X
    ahead = gap + min(max(slope * v * PREVIEW, -0.5), 0.5)
    if not all(math.isfinite(z) for z in (gap, room, ahead)) or not 0.3 < gap < 2.5:
      return None
    want = HALF_WIDTH + self.margin + REAR_CUT * k
    want = min(want, (gap + room) / 2.0)    # 좁은 길: 가운데보다 바깥으로는 안 감
    err = max(want - ahead, 0.0)
    fit = min(max((room - OUTER_MIN) / (OUTER_FULL - OUTER_MIN), 0.0), 1.0)
    on = min(max((k - CURV_ON[0]) / (CURV_ON[1] - CURV_ON[0]), 0.0), 1.0)
    return err, fit * on

  def update(self, dt: float, v: float, enabled: bool, active: bool, blocked: bool, model_curv: float, x, left, right,
             p_left: float, p_right: float, std_left: float, std_right: float,
             edge_left: float, edge_right: float) -> float:
    """모델 곡률에 더할 값 (1/m, 오른쪽 +)."""
    if not enabled or not active or not math.isfinite(model_curv) or not math.isfinite(v):
      self.reset()
      return 0.0
    r = None
    if not blocked and SPEED[0] <= v <= SPEED[1] and len(left) and len(right):
      r = self._need(v, model_curv, x, left, right, p_left, p_right, std_left, std_right, edge_left, edge_right)
    side = 1.0 if model_curv > 0 else -1.0
    if (self.acc > 0.0 or self.out > 0.0) and side != self.side and self.side != 0.0:
      r = None                              # 커브 방향이 바뀌면 먼저 0으로
    target = 0.0
    if r is not None:
      err, scale = r
      self.err_f = err if self.err_f is None else self.err_f + min(dt / TAU, 1.0) * (err - self.err_f)
      target = min(KP * self.err_f, A_MAX) * scale
    else:
      self.err_f = None
    step = A_RATE * dt
    self.acc = max(self.acc + min(max(target - self.acc, -step), step), 0.0)
    self.out += min(dt / TAU_OUT, 1.0) * (self.acc / max(v, SPEED[0]) ** 2 - self.out)
    if self.acc <= 0.0 and self.out < 1e-6:
      self.out = 0.0
      self.side = side
      return 0.0
    if side != self.side:
      if self.side != 0.0:
        return 0.0                          # 반대 커브에서는 절대 안쪽으로 밀지 않음
      self.side = side
    return -self.side * min(self.out, FRAC_MAX * abs(model_curv))
