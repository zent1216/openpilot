"""준파일럿: 앞차에 바짝 붙었을 때 왼쪽으로 파고드는 것 막기 (2026-12-10 주행 분석).

주행 모델이 정체 중 앞차 뒤에서 왼쪽으로 0.3~0.5m 치우치는 경향(사람이 앞차 너머를 보려고 왼쪽으로 나가는 습관을 배운 것)이 있어,
아래 조건일 때만 차로 중앙 쪽(오른쪽)으로 작게 되돌리는 곡률을 더한다. 왼쪽으로는 절대 밀지 않는다.
- 앞차가 가까움(12m 이내 또는 1.2초 이내), 시속 35km 이하(25km 이하에서 최대, 그 위는 차로 가운데 학습이 맡음)
- 양쪽 차선이 보이고 차로 폭이 정상, 반경 100m보다 급한 커브가 아님
- 깜빡이·차선 변경 중이 아님

12/24 정체 로그: 예전 조향 보정과 함께 꺼져 있어 보정이 0이었고, 차로 가운데보다 0.2~0.3m 왼쪽으로 갔음(운전자는 15초 넘게
오른쪽으로 밀고 있었고, 놓으면 다시 왼쪽으로 감). 그래서 예전 조향 보정·'조향 우선' 스위치와 따로 동작하게 하고, 운전자가
오른쪽으로 밀 때는 보정을 지우지 않고 지킨다(놓았을 때 왼쪽으로 튀지 않게). 왼쪽으로 돌리면 바로 양보한다.
"""
import math

LEAD_NEAR_DIST = 12.0  # m
LEAD_NEAR_TIME = 1.2  # s
SPEED_FULL = 25 / 3.6
SPEED_ZERO = 35 / 3.6
SPEED_MIN = (0.5, 1.5)  # m/s, 거의 멈췄을 때는 핸들을 돌리지 않음
LINE_PROB_MIN = 0.5
LANE_WIDTH_RANGE = (2.2, 4.5)
CURV_MAX = 0.01  # 1/m, 이보다 급한 커브·교차로 회전은 모델에 맡김
DEADBAND = 0.1  # m, 이만큼까지 왼쪽은 허용
GAIN = 0.03  # 1/m 곡률 / m (12/24 로그로 만든 모의주행: 왼쪽 31~41cm → 13~17cm, 핸들 흔들림은 거의 같음)
HOLD_RIGHT_MAX = 0.2  # m, 운전자가 이보다 오른쪽까지 밀면 지키지 않고 서서히 뺌
MAX_CORRECTION = 0.003  # 1/m, 보정 곡률 상한
FILTER_TAU = 1.0  # s, 보정이 켜지고 꺼질 때 부드럽게


def lane_offset(left_y: float, right_y: float) -> float:
  """차로 중앙 대비 내 위치(m). +는 오른쪽, -는 왼쪽. 차선 y는 오른쪽이 +."""
  return -(left_y + right_y) / 2.0


class CloseLeadCentering:
  def __init__(self):
    self.correction = 0.0  # 1/m, 음수 = 오른쪽

  def reset(self):
    self.correction = 0.0

  def _usable(self, v_ego: float, lead_present: bool, d_rel: float, left_y: float, right_y: float,
              left_prob: float, right_prob: float, model_curv: float) -> bool:
    if not lead_present or not all(math.isfinite(x) for x in (v_ego, d_rel, left_y, right_y, left_prob, right_prob, model_curv)):
      return False
    return ((d_rel < LEAD_NEAR_DIST or d_rel < LEAD_NEAR_TIME * v_ego) and v_ego < SPEED_ZERO and
            min(left_prob, right_prob) >= LINE_PROB_MIN and abs(model_curv) <= CURV_MAX and
            LANE_WIDTH_RANGE[0] <= right_y - left_y <= LANE_WIDTH_RANGE[1])

  def update(self, dt: float, v_ego: float, lead_present: bool, d_rel: float, left_y: float, right_y: float,
             left_prob: float, right_prob: float, blocked: bool, model_curv: float = 0.0, pushing_right: bool = False) -> float:
    """blocked: 깜빡이·차선 변경·운전자가 왼쪽으로 돌림 → 바로 양보. pushing_right: 운전자가 오른쪽으로 밀고 있음."""
    if blocked:
      self.correction = 0.0
      return 0.0
    tgt = 0.0
    if self._usable(v_ego, lead_present, d_rel, left_y, right_y, left_prob, right_prob, model_curv):
      left_by = -lane_offset(left_y, right_y)   # 왼쪽으로 치우친 만큼 (+)
      speed_w = min(max((SPEED_ZERO - v_ego) / (SPEED_ZERO - SPEED_FULL), 0.0), 1.0)
      speed_w *= min(max((v_ego - SPEED_MIN[0]) / (SPEED_MIN[1] - SPEED_MIN[0]), 0.0), 1.0)
      tgt = -min(GAIN * max(left_by - DEADBAND, 0.0), MAX_CORRECTION) * speed_w
      if pushing_right and left_by > -HOLD_RIGHT_MAX:
        tgt = min(tgt, self.correction)   # 운전자가 밀어서 가운데로 온 동안은 지킴 (놓을 때 왼쪽으로 튀지 않게)
    self.correction += (tgt - self.correction) * min(dt / FILTER_TAU, 1.0)
    self.correction = min(0.0, max(-MAX_CORRECTION, self.correction))
    return self.correction
