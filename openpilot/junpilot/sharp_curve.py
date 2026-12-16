"""준파일럿: 급커브 미리 알림 (PV5 각도 조향).

PV5 조향 신호는 핸들 120도까지만 낼 수 있어서, 헤어핀처럼 더 크게 꺾어야 하는 커브는 오파 혼자 못 돈다.
모델이 내다본 경로(0.5~3초 앞)의 곡률로 필요한 핸들 각도를 어림해서, 한계를 넘을 것 같으면 미리 알린다.
- 깜빡이를 켰으면(골목·교차로 회전) 알리지 않음: 그때는 이미 깜빡이 양보가 있음
- 한 커브에서 한 번만: 필요한 각도가 충분히 줄어든 뒤(직선 복귀)에야 다시 알릴 수 있음
표시 전용 판단이라 조향·가감속에는 쓰지 않는다.
"""
import math

WARN_ANGLE = 110.    # deg, 이보다 크게 꺾어야 하면 알림
REARM_ANGLE = 60.    # deg, 이 아래로 REARM_TIME 동안 있어야 다음 알림 가능
REARM_TIME = 2.0     # s
HOLD_TIME = 3.0      # s, 알림을 띄워 두는 시간
MIN_SPEED = 3.0      # m/s
MAX_SPEED = 70. / 3.6
LOOK_FROM, LOOK_TO = 0.5, 3.0  # s 앞


def needed_angle(times, yaw_rates, speeds, wheelbase: float, steer_ratio: float) -> float:
  """모델 경로에서 LOOK_FROM~LOOK_TO초 사이 가장 크게 꺾어야 하는 핸들 각도(도, 절댓값)."""
  worst = 0.0
  for t, r, v in zip(times, yaw_rates, speeds):
    if LOOK_FROM <= t <= LOOK_TO and v > 1.0 and math.isfinite(r) and math.isfinite(v):
      curv = r / v
      worst = max(worst, abs(math.degrees(math.atan(curv * wheelbase))) * steer_ratio)
  return worst


class SharpCurve:
  def __init__(self):
    self.armed = True
    self.show_left = 0.0
    self.calm_t = 0.0

  def update(self, dt: float, angle: float, v_ego: float, active: bool, blinker: bool) -> bool:
    """알림을 띄워야 하면 True."""
    if angle < REARM_ANGLE:
      self.calm_t += dt
      if self.calm_t >= REARM_TIME:
        self.armed = True
    else:
      self.calm_t = 0.0
    if (self.armed and active and not blinker and MIN_SPEED < v_ego < MAX_SPEED and angle > WARN_ANGLE):
      self.armed = False
      self.show_left = HOLD_TIME
    if self.show_left > 0:
      self.show_left = max(self.show_left - dt, 0.0)
      return True
    return False
