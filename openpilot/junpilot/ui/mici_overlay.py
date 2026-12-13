"""준파일럿: 콤마4(mici) 주행 화면 추가 표시.

- 깜빡이 방향 예상 차선 (파란색)
- 측후방 차량 접근 경고 (화면 가장자리 빨간 막대, 그쪽 깜빡이를 켜면 깜빡임)
  경고음은 공식 '차선 변경 차단(laneChangeBlocked)' 알림이 담당
- 순정 크루즈 차간거리 단계 (왼쪽 아래 막대 4개)
- 신호 상태 추정 (오른쪽 위, 빨강=정지 신호 / 초록=출발 신호). 모델 정지 계획으로 추정한 것 (traffic.py)
- 자동 감속 이유 (오른쪽 위 주황 표시: 커브 모양 / 카메라 모양 + 낮춘 목표 속도). 앞차 없이 줄일 때 팬텀 브레이크로
  오해하지 않게 (12/13 로그)
앞차 추적 표시는 mici/onroad/model_renderer.py 의 리드 막대를 순정 크루즈 차량에서도 켜서 보여준다.
장치 글꼴에 한글이 없을 수 있어 화면에는 숫자·도형만 그린다.
"""
import math

import numpy as np
import raylib_nb as rl

from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.junpilot.traffic import GREEN, NONE, RED, TrafficLight
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

LANE_COLOR = (55, 138, 221)
BSM_COLOR = (255, 30, 30)  # 진한 빨강 (불투명)
DEFAULT_LANE_WIDTH = 3.6
LANE_LINE_PROB = 0.3
TARGET_LANE_DIST = (4.0, 60.0)
BSM_WIDTH = 34
REASON_COLOR = (255, 160, 40)
REASON_CURVE, REASON_CAMERA = 1, 2


def target_lane_corners(lines: list[np.ndarray], probs: np.ndarray, path: np.ndarray, left: bool, z_off: float) -> np.ndarray | None:
  """옆 차선 영역을 차량 좌표(x 앞, y 왼쪽+, z)의 다각형 꼭짓점으로 반환.

  lines: 모델 차선 4개 [먼 왼쪽, 왼쪽, 오른쪽, 먼 오른쪽], 각 (N,3)
  내 차선 쪽 선은 보이면 그 선, 바깥 선이 안 보이면 차선 폭 3.6m 가정.
  모델 좌표의 y는 오른쪽이 +이므로 그대로 쓴다 (draw는 변환 행렬이 처리).
  """
  inner_i, outer_i = (1, 0) if left else (2, 3)
  inner, outer = lines[inner_i], lines[outer_i]
  if len(path) < 2 or len(inner) < 2 or probs[inner_i] < LANE_LINE_PROB:
    return None
  xs = np.linspace(*TARGET_LANE_DIST, 12)
  xs = xs[xs <= inner[-1, 0]]
  if len(xs) < 2:
    return None
  y_in = np.interp(xs, inner[:, 0], inner[:, 1])
  sign = -1.0 if left else 1.0
  if len(outer) >= 2 and probs[outer_i] >= LANE_LINE_PROB:
    y_out = np.interp(xs, outer[:, 0], outer[:, 1])
  else:
    y_out = y_in + sign * DEFAULT_LANE_WIDTH
  z = np.interp(xs, path[:, 0], path[:, 2]) + z_off
  near_side = np.column_stack((xs, y_in, z))
  far_side = np.column_stack((xs, y_out, z))[::-1]
  return np.vstack((near_side, far_side)).astype(np.float32)


def project(transform: np.ndarray, corners: np.ndarray) -> np.ndarray | None:
  pts = transform @ corners.T
  if np.any(pts[2] <= 1e-3):
    return None
  return (pts[:2] / pts[2]).T.astype(np.float32)


class JunpilotOverlay:
  def __init__(self):
    self.lane_alpha = 0.0
    self.bsm_alpha = [0.0, 0.0]
    self.traffic = TrafficLight()
    self.tl_alpha = 0.0
    self.tl_color = (0, 0, 0)
    self.reason_alpha = 0.0
    self.reason = 0
    self.reason_kph = 0
    self._font = None

  @staticmethod
  def _ease(cur: float, target: float, rate: float = 0.25) -> float:
    return cur + (target - cur) * rate

  def render(self, rect: rl.Rectangle, model_renderer, sm, engaged: bool):
    cs = sm['carState']
    self._draw_target_lane(rect, model_renderer, cs)
    self._draw_bsm(rect, cs)
    if cs.cruiseState.enabled and cs.junpilotCruiseGap > 0:
      self._draw_gap(rect, cs.junpilotCruiseGap)
    self._draw_traffic(rect, sm, cs)
    try:
      self._draw_reason(rect, sm['carControl'].cruiseControl)
    except Exception:
      pass  # 표시 하나 때문에 주행 화면이 멈추면 안 됨

  def _draw_reason(self, rect, cc):
    reason = int(getattr(cc, "junpilotTargetReason", 0))
    if reason in (REASON_CURVE, REASON_CAMERA) and cc.junpilotTargetSpeed > 0:
      self.reason, self.reason_kph = reason, int(round(cc.junpilotTargetSpeed * 3.6))
    else:
      reason = 0
    self.reason_alpha = self._ease(self.reason_alpha, 1.0 if reason else 0.0, 0.3)
    if self.reason_alpha < 0.02 or not self.reason:
      return
    if self._font is None:
      self._font = gui_app.font(FontWeight.BOLD)
    a = int(255 * self.reason_alpha)
    col = rl.Color(*REASON_COLOR, a)
    text = str(self.reason_kph)
    size = 40
    tw = measure_text_cached(self._font, text, size).x
    w, h = 64 + tw + 18, 56
    x, y = rect.x + rect.width - w - 28, rect.y + 74  # 신호 표시 아래
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.4, 8, rl.Color(0, 0, 0, int(160 * self.reason_alpha)))
    cx, cy = x + 32, y + h / 2
    if self.reason == REASON_CURVE:
      # 꺾이는 화살표 (↱): 세로 막대 + 가로 막대 + 화살촉
      rl.draw_rectangle_rounded(rl.Rectangle(cx - 14, cy - 8, 8, 26), 0.5, 4, col)
      rl.draw_rectangle_rounded(rl.Rectangle(cx - 14, cy - 8, 24, 8), 0.5, 4, col)
      head = [(cx + 20, cy - 4), (cx + 8, cy - 16), (cx + 8, cy + 8)]
      rl.draw_triangle_fan(head, len(head), col)
    else:
      # 카메라 모양
      rl.draw_rectangle_rounded(rl.Rectangle(cx - 18, cy - 12, 36, 24), 0.3, 6, col)
      rl.draw_circle(int(cx), int(cy), 7, rl.Color(0, 0, 0, a))
      rl.draw_rectangle_rec(rl.Rectangle(cx - 8, cy - 17, 12, 6), col)
    rl.draw_text_ex(self._font, text, rl.Vector2(x + 64, y + (h - size) / 2), size, 0, col)

  def _draw_traffic(self, rect, sm, cs):
    md, lead = sm['modelV2'], sm['radarState'].leadOne
    st = self.traffic.update(rl.get_time(), cs.vEgo, list(md.velocity.x), list(md.position.x), lead.present, lead.dRel)
    if st == RED:
      self.tl_color = (226, 75, 74)
    elif st == GREEN:
      self.tl_color = (62, 207, 142)
    self.tl_alpha = self._ease(self.tl_alpha, 1.0 if st != NONE else 0.0, 0.3)
    if self.tl_alpha < 0.02:
      return
    r = 16
    box = rl.Rectangle(rect.x + rect.width - 2 * r - 28, rect.y + 14, 2 * r + 14, 2 * r + 14)
    rl.draw_rectangle_rounded(box, 0.4, 8, rl.Color(0, 0, 0, int(150 * self.tl_alpha)))
    rl.draw_circle(int(box.x + box.width / 2), int(box.y + box.height / 2), r, rl.Color(*self.tl_color, int(255 * self.tl_alpha)))

  def _draw_target_lane(self, rect, mr, cs):
    left = cs.leftBlinker and not cs.rightBlinker
    right = cs.rightBlinker and not cs.leftBlinker
    self.lane_alpha = self._ease(self.lane_alpha, 0.35 if (left or right) else 0.0)
    if self.lane_alpha < 0.02 or not (left or right):
      return
    lines = [ll.raw_points for ll in mr._lane_lines]
    corners = target_lane_corners(lines, mr._lane_line_probs, mr._path.raw_points, left, mr._path_offset_z)
    if corners is None:
      return
    pts = project(mr._car_space_transform, corners)
    if pts is None:
      return
    pts = pts + np.array([mr._rect.x, mr._rect.y], dtype=np.float32)
    blocked = cs.leftBlindspot if left else cs.rightBlindspot
    color = BSM_COLOR if blocked else LANE_COLOR
    a = min(1.0, self.lane_alpha * 2.2) if blocked else self.lane_alpha  # 막힌 차선은 진하게
    draw_polygon(rect, pts, rl.Color(*color, int(255 * a)))

  def _draw_bsm(self, rect, cs):
    # 준파일럿: 반투명 대신 불투명 빨간 막대 + 흰 테두리 + 경고 세모로 눈에 확 띄게
    t = rl.get_time()
    for i, (spot, blinker) in enumerate(((cs.leftBlindspot, cs.leftBlinker), (cs.rightBlindspot, cs.rightBlinker))):
      target = 0.0
      if spot:
        # 그쪽 깜빡이를 켜면 빠르게 깜빡여 더 강하게 경고
        target = (1.0 if math.sin(t * 2 * math.pi * 4) > 0 else 0.3) if blinker else 1.0
      self.bsm_alpha[i] = self._ease(self.bsm_alpha[i], target, 0.6)
      if self.bsm_alpha[i] < 0.02:
        continue
      a = int(255 * self.bsm_alpha[i])
      x = rect.x if i == 0 else rect.x + rect.width - BSM_WIDTH
      top = rect.y + rect.height * 0.38  # 위쪽 속도 글자와 안 겹치게
      bar = rl.Rectangle(x, top, BSM_WIDTH, rect.y + rect.height - top)
      rl.draw_rectangle_rounded(bar, 0.5, 8, rl.Color(*BSM_COLOR, a))
      rl.draw_rectangle_rounded_lines_ex(bar, 0.5, 8, 3, rl.Color(255, 255, 255, a))
      # 막대 옆 경고 세모 (!)
      cx = x + BSM_WIDTH + 34 if i == 0 else x - 34
      cy = rect.y + rect.height * 0.64
      border = [(cx + 34, cy + 27), (cx, cy - 35), (cx - 34, cy + 27)]
      tri = [(cx + 29, cy + 24), (cx, cy - 30), (cx - 29, cy + 24)]
      rl.draw_triangle_fan(border, len(border), rl.Color(255, 255, 255, a))
      rl.draw_triangle_fan(tri, len(tri), rl.Color(*BSM_COLOR, a))
      rl.draw_rectangle_rounded(rl.Rectangle(cx - 4, cy - 14, 8, 24), 0.5, 4, rl.Color(255, 255, 255, a))
      rl.draw_circle(int(cx), int(cy + 16), 4, rl.Color(255, 255, 255, a))

  @staticmethod
  def _draw_gap(rect, gap: int):
    w, gapx, base_y = 12, 5, rect.y + rect.height - 14
    x0 = rect.x + 18
    rl.draw_rectangle_rounded(rl.Rectangle(x0 - 8, base_y - 30, 4 * w + 3 * gapx + 16, 38), 0.35, 6, rl.Color(0, 0, 0, 140))
    for i in range(4):
      h = 8 + 5 * i
      a = 230 if i < gap else 60
      rl.draw_rectangle_rounded(rl.Rectangle(x0 + i * (w + gapx), base_y - h, w, h), 0.3, 4, rl.Color(255, 255, 255, a))
