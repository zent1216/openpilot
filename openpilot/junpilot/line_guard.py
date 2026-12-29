"""준파일럿: 가드레일·연석을 차선으로 착각하는 것 막기 (2026-12-29).

한강대교 1차로 기록(12/24 19:35): 노란 선이 흐리거나 끊기면 모델이 그 바깥의 가드레일 턱을 왼쪽 차선으로 잡았다.
왼쪽 선만 1.1m → 1.7m 로 튀고 오른쪽 선은 그대로라, 차로 가운데가 실제보다 왼쪽에 있는 것으로 보여
가운데 맞추기까지 함께 왼쪽을 가운데로 여겼다 (운전자는 그동안 계속 오른쪽으로 밀고 있었음).

방법: 두 줄이 또렷할 때 차로 폭을 기억해 두고, 폭이 갑자기 넓어지면서 왼쪽 줄만 흐려지면
그 줄은 믿지 않고 '또렷한 오른쪽 줄 + 기억한 폭'으로 대신한다. 오른쪽은 진출로 때문에 정상적으로도
자주 넓어지고 같은 착각이 기록에 없어 건드리지 않는다.
진짜로 차로가 넓어진 경우(두 줄 다 다시 또렷함)나 오래 간 경우(HOLD_M)는 바로 놓아준다.
모델이 정한 길은 건드리지 않고, 가운데 맞추기들이 보는 차선만 바로잡는다.
"""
import math

GOOD_PROB = 0.85      # 폭을 기억할 때 두 줄 확신도
GOOD_STD = 0.22       # 폭을 기억할 때 두 줄 흔들림 (m). 가드레일을 잡은 동안은 0.24~0.5
WIDTH = (2.2, 3.9)    # 기억할 수 있는 차로 폭 (m)
WIDTH_TAU = 3.0       # 폭 평균 시간 (초)
WIDER = 0.25          # 기억한 폭보다 이만큼 넓어지면 의심 (m)
BACK = 0.15           # 이 안으로 돌아오면 다시 믿음 (m)
PROB_GAP = 0.10       # 의심하는 줄이 반대쪽보다 이만큼 더 흐려야 함
SURE_PROB = 0.70      # 대신 쓸 반대쪽 줄의 최소 확신도
REAL_T = 1.0          # 넓어진 채 두 줄 다 또렷한 시간이 이만큼이면 진짜 넓은 차로 (초)
HOLD_M = 150.0        # 대신 쓰는 최대 거리 (m)
MEMORY_M = 300.0      # 또렷한 두 줄을 마지막으로 본 뒤 폭을 믿는 거리 (m)
MIN_V = 1.0           # m/s. 거의 멈추면 두 줄 간격이 원래 넓게 보여 폭을 배우지 않음


class LineGuard:
  def __init__(self):
    self.reset()

  def reset(self):
    self.width: float | None = None
    self.side = 0          # -1 왼쪽 줄을 대신함, 0 그대로
    self.held_m = 0.0
    self.seen_m = 0.0
    self.real_t = 0.0
    self.expired = False   # HOLD_M 을 넘겨 놓아줌. 또렷한 두 줄을 다시 볼 때까지 끼어들지 않음

  def update(self, dt: float, v: float, left_y: float, right_y: float, left_p: float, right_p: float,
             left_std: float, right_std: float, changing: bool) -> int:
    """믿지 말아야 할 쪽 (-1 왼쪽, 0 없음). changing: 깜빡이·차선 변경."""
    if changing or not all(math.isfinite(x) for x in (v, left_y, right_y, left_p, right_p, left_std, right_std)):
      self.reset()
      return 0
    width = right_y - left_y
    clear = min(left_p, right_p) >= GOOD_PROB and max(left_std, right_std) <= GOOD_STD
    self.seen_m += max(v, 0.0) * dt
    if self.width is not None and self.seen_m > MEMORY_M:
      self.reset()

    wider = self.width is not None and width - self.width > (BACK if self.side else WIDER)
    if clear and v >= MIN_V and WIDTH[0] <= width <= WIDTH[1]:
      # 넓어진 폭이 또렷하면 잠깐 지켜본 뒤 받아들인다
      self.real_t = self.real_t + dt if wider else 0.0
      if self.width is None or self.real_t >= REAL_T:
        self.width, wider, self.real_t = width, False, 0.0
      elif not wider:
        self.width += min(dt / WIDTH_TAU, 1.0) * (width - self.width)
      if not wider:
        self.seen_m, self.expired = 0.0, False
    else:
      self.real_t = 0.0

    if not wider:
      self.side, self.held_m = 0, 0.0
      return 0
    if self.side == 0 and not self.expired:
      if left_p <= right_p - PROB_GAP and left_std > right_std and right_p >= SURE_PROB:
        self.side = -1
    if self.side:
      self.held_m += max(v, 0.0) * dt
      if self.held_m > HOLD_M:
        self.side, self.held_m, self.expired = 0, 0.0, True
      elif right_p < SURE_PROB * 0.8:   # 기댈 오른쪽 줄도 흐려짐. 다시 또렷해지면 이어서 대신함
        self.side = 0
    return self.side

  def fix(self, left_y, right_y, left_p: float, right_p: float):
    """(왼쪽 y들, 오른쪽 y들, 왼쪽 확신도, 오른쪽 확신도). 의심하는 줄만 또렷한 줄에서 폭만큼 옮겨 만든다."""
    if self.side < 0 and self.width is not None:
      return [y - self.width for y in right_y], right_y, right_p, right_p
    return left_y, right_y, left_p, right_p
