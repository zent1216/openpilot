from collections import deque

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.constants import CV


CAMERA_OFFSET = 0.04
LDW_MIN_SPEED = 31 * CV.MPH_TO_MS
LANE_DEPARTURE_THRESHOLD = 0.1

# 준파일럿 (12/16 비 오는 밤 로그): 젖은 노면 반사로 모델이 차선을 20~30cm 안쪽으로 잘못 보면, PV5(폭 1.9m)는
# 좁은 차로(2.5~2.6m)에서 여유가 한쪽 30cm 남짓이라 가운데로 가도 경고가 순간순간 울렸다.
# - 좁은 차로에서는 경고 조건이 이만큼 이어질 때만 울린다 (순간 튀는 값 무시)
# - 차선 위치가 한 프레임(0.05초)에 크게 튀면(반사·오인식) 그 뒤 0.5초는 그 쪽 경고를 쉰다.
#   진짜로 벗어날 때는 초속 1m로 밀려도 한 프레임에 5cm라 막히지 않는다.
NARROW_LANE_WIDTH = 3.0      # m
NARROW_HOLD = 0.5            # s
JUMP_WINDOW = 0.5            # s
JUMP_STEP = 0.15             # m (한 프레임 사이 변화. 초속 3m에 해당해 실제 차 움직임으로는 나올 수 없음)


class _Side:
  def __init__(self):
    self.hist: deque = deque(maxlen=int(round(JUMP_WINDOW / DT_MDL)) + 1)
    self.t = 0.0

  def reset(self):
    self.hist.clear()
    self.t = 0.0

  def step(self, visible: bool, y: float, raw: bool, need: float) -> bool:
    if not visible:
      self.reset()
      return False
    self.hist.append(y)
    jumpy = any(abs(b - a) > JUMP_STEP for a, b in zip(self.hist, list(self.hist)[1:], strict=False))
    if raw and not jumpy:
      self.t += DT_MDL
    else:
      self.t = 0.0
    return raw and not jumpy and self.t >= need - 1e-6


class LaneDepartureWarning:
  def __init__(self):
    self.left = False
    self.right = False
    self.last_blinker_frame = 0
    self._l = _Side()
    self._r = _Side()

  def update(self, frame, modelV2, CS, CC):
    if CS.leftBlinker or CS.rightBlinker:
      self.last_blinker_frame = frame

    recent_blinker = (frame - self.last_blinker_frame) * DT_MDL < 5.0  # 5s blinker cooldown
    ldw_allowed = CS.vEgo > LDW_MIN_SPEED and not recent_blinker and not CC.latActive

    desire_prediction = modelV2.meta.desirePrediction
    if len(desire_prediction) and ldw_allowed:
      right_lane_visible = modelV2.laneLineProbs[2] > 0.5
      left_lane_visible = modelV2.laneLineProbs[1] > 0.5
      l_lane_change_prob = desire_prediction[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_prediction[log.Desire.laneChangeRight]

      lane_lines = modelV2.laneLines
      ly, ry = lane_lines[1].y[0], lane_lines[2].y[0]
      l_lane_close = left_lane_visible and (ly > -(1.08 + CAMERA_OFFSET))
      r_lane_close = right_lane_visible and (ry < (1.08 - CAMERA_OFFSET))

      narrow = left_lane_visible and right_lane_visible and (ry - ly) < NARROW_LANE_WIDTH
      need = NARROW_HOLD if narrow else 0.0
      self.left = self._l.step(left_lane_visible, ly, bool(l_lane_change_prob > LANE_DEPARTURE_THRESHOLD and l_lane_close), need)
      self.right = self._r.step(right_lane_visible, ry, bool(r_lane_change_prob > LANE_DEPARTURE_THRESHOLD and r_lane_close), need)
    else:
      self.left, self.right = False, False
      self._l.reset()
      self._r.reset()

  @property
  def warning(self) -> bool:
    return bool(self.left or self.right)
