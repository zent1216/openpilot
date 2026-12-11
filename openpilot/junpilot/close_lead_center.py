"""준파일럿: 앞차에 바짝 붙었을 때 왼쪽으로 파고드는 것 막기 (2026-12-10 주행 분석).

주행 모델이 정체 중 앞차 뒤에서 왼쪽으로 0.3~0.5m 치우치는 경향(사람이 앞차 너머를 보려고 왼쪽으로 나가는 습관을 배운 것)이 있어,
아래 조건일 때만 차로 중앙 쪽(오른쪽)으로 작게 되돌리는 곡률을 더한다. 왼쪽으로는 절대 밀지 않는다.
- 앞차가 가까움(12m 이내 또는 1.2초 이내), 시속 40km 이하(30km 이하에서 최대)
- 양쪽 차선이 확실하고 차로 폭이 정상
- 깜빡이·차선 변경·운전자 핸들 조작 중이 아님
"""
import math

LEAD_NEAR_DIST = 12.0  # m
LEAD_NEAR_TIME = 1.2  # s
SPEED_FULL = 30 / 3.6
SPEED_ZERO = 40 / 3.6
LINE_PROB_MIN = 0.7
LANE_WIDTH_RANGE = (2.4, 4.5)
DEADBAND = 0.2  # m, 이만큼까지 왼쪽은 허용 (사람도 이 정도는 움직임)
LOOKAHEAD_MIN = 8.0  # m, 되돌릴 때 바라보는 거리 (짧을수록 세게)
LOOKAHEAD_TIME = 1.5  # s
MAX_CORRECTION = 0.003  # 1/m, 보정 곡률 상한
FILTER_TAU = 0.5  # s, 보정이 켜지고 꺼질 때 부드럽게


def lane_offset(left_y: float, right_y: float) -> float:
  """차로 중앙 대비 내 위치(m). +는 오른쪽, -는 왼쪽. 차선 y는 오른쪽이 +."""
  return -(left_y + right_y) / 2.0


class CloseLeadCentering:
  def __init__(self):
    self.correction = 0.0  # 1/m, 음수 = 오른쪽

  def reset(self):
    self.correction = 0.0

  def target(self, v_ego: float, lead_present: bool, d_rel: float, left_y: float, right_y: float,
             left_prob: float, right_prob: float, blocked: bool) -> float:
    if blocked or not lead_present:
      return 0.0
    if not (d_rel < LEAD_NEAR_DIST or d_rel < LEAD_NEAR_TIME * v_ego):
      return 0.0
    if v_ego >= SPEED_ZERO or left_prob < LINE_PROB_MIN or right_prob < LINE_PROB_MIN:
      return 0.0
    if not all(math.isfinite(x) for x in (left_y, right_y)):
      return 0.0
    width = right_y - left_y
    if not (LANE_WIDTH_RANGE[0] <= width <= LANE_WIDTH_RANGE[1]):
      return 0.0
    err = -lane_offset(left_y, right_y) - DEADBAND  # 왼쪽으로 deadband 넘게 벗어난 만큼 (+)
    if err <= 0.0:
      return 0.0
    look = max(LOOKAHEAD_MIN, LOOKAHEAD_TIME * v_ego)
    k = min(2.0 * err / (look * look), MAX_CORRECTION)
    speed_w = 1.0 if v_ego <= SPEED_FULL else (SPEED_ZERO - v_ego) / (SPEED_ZERO - SPEED_FULL)
    return -k * speed_w

  def update(self, dt: float, v_ego: float, lead_present: bool, d_rel: float, left_y: float, right_y: float,
             left_prob: float, right_prob: float, blocked: bool) -> float:
    tgt = self.target(v_ego, lead_present, d_rel, left_y, right_y, left_prob, right_prob, blocked)
    if blocked:
      self.correction = 0.0  # 운전자 조작·깜빡이는 바로 양보
    else:
      self.correction += (tgt - self.correction) * min(dt / FILTER_TAU, 1.0)
    self.correction = min(0.0, max(-MAX_CORRECTION, self.correction))
    return self.correction
