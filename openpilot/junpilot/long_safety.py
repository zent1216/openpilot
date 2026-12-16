"""준파일럿 롱컨 보정 (2026-12 주행 분석 반영).

1) 앞차 급제동 대응: 앞차가 확실히 감속 중이면 '곧 감속을 멈출 것'이라고 가정하지 않고 감속이 이어진다고 보고 계산
2) 감속 시작: '일찍 부드럽게'의 간격 늘림을 충돌까지 남은 시간이 짧을 때만 적용 → 멀리서부터 미리 줄이는 답답함 줄임
3) 야간 최소 간격: 해가 진 뒤 30km/h 이상에서는 차간 1단계(0.6초)도 최소 1.0초
4) 앞차 쪽 가속 제한: 앞차보다 빠르거나 비슷한데 이미 가까우면 더 가속하지 않음
"""
import math
from datetime import datetime, timedelta, timezone, UTC

# 1) 앞차 감속이 이 값보다 세면(m/s²) 감속이 이어진다고 봄
LEAD_BRAKE_ACCEL = -1.0
LEAD_BRAKE_TAU = 0.3  # 작을수록 앞차 감속이 오래 이어진다고 가정 (원래 1.5)

# 2) 감속 시작 단계별: (이 시간 이하에서 최대, 이 시간 이상에서 0) — 충돌까지 남은 시간(초)
EARLY_DECEL_TTC = {0: (5.0, 9.0), 1: (4.0, 7.0)}

# 3) 야간 최소 간격
NIGHT_MIN_T_FOLLOW = 1.0
NIGHT_MIN_SPEED = 30 / 3.6
KST = timezone(timedelta(hours=9))

# 4) 앞차 쪽 가속 제한
ACCEL_CAP_TOWARD_LEAD = 0.2
ACCEL_CAP_MARGIN_T = 0.6  # 원하는 간격 + 이만큼(초) 안쪽이면 제한
ACCEL_CAP_SPEED_MARGIN = 0.3  # 앞차보다 이만큼(m/s) 느린 것까지 '비슷하다'로 봄


def lead_accel_tau(a_lead: float, a_lead_tau: float) -> float:
  """앞차가 감속 중이면 감속이 금방 풀린다고 가정하지 않도록 시간 상수를 줄임."""
  if a_lead < LEAD_BRAKE_ACCEL:
    return min(a_lead_tau, LEAD_BRAKE_TAU)
  return a_lead_tau


def early_decel_factor(mode: int, d_rel: float, closing: float) -> float:
  """'감속 시작' 간격 늘림을 얼마나 적용할지 (0~1). 충돌까지 남은 시간이 길면 0."""
  win = EARLY_DECEL_TTC.get(mode)
  if win is None or closing <= 0.0 or d_rel <= 0.0:
    return 0.0
  ttc = d_rel / closing
  full, zero = win
  if ttc <= full:
    return 1.0
  if ttc >= zero:
    return 0.0
  return (zero - ttc) / (zero - full)


def _sun_hours_kst(day_of_year: int) -> tuple[float, float]:
  """서울 기준 대략적인 일출·일몰 시각(시). 하지 약 5:11/19:57, 동지 약 7:43/17:17."""
  half = 6.08 + 1.30 * math.cos(2 * math.pi * (day_of_year - 172) / 365.0)
  mid = 12.55
  return mid - half, mid + half


def is_night(now: datetime | None = None) -> bool:
  """해가 진 뒤~뜨기 전이면 True. 시계가 맞지 않으면(2024년 이전) False."""
  now = now or datetime.now(UTC)
  if now.tzinfo is None:
    now = now.replace(tzinfo=UTC)
  if now.year < 2024:
    return False
  k = now.astimezone(KST)
  rise, sset = _sun_hours_kst(k.timetuple().tm_yday)
  h = k.hour + k.minute / 60.0
  return h < rise or h > sset


def night_t_follow(t_follow: float, v_ego: float, night: bool) -> float:
  if night and v_ego > NIGHT_MIN_SPEED:
    return max(t_follow, NIGHT_MIN_T_FOLLOW)
  return t_follow


def cap_accel_toward_lead(a_target: float, v_ego: float, lead_present: bool, d_rel: float, v_lead: float,
                          t_follow: float, stop_distance: float = 6.0) -> float:
  """앞차보다 빠르거나 비슷한데 이미 원하는 간격 근처면 가속을 작게 제한. 감속은 그대로."""
  if not lead_present or a_target <= ACCEL_CAP_TOWARD_LEAD:
    return a_target
  if v_ego < v_lead - ACCEL_CAP_SPEED_MARGIN:
    return a_target
  if d_rel < (t_follow + ACCEL_CAP_MARGIN_T) * v_ego + stop_distance:
    return ACCEL_CAP_TOWARD_LEAD
  return a_target


# 가까운 앞차가 갑자기 사라질 때 바로 가속하지 않기 (2026-12-12 08:58 로그).
# 커브에서 앞차가 차로를 빠져나가면 레이더가 먼저 놓쳐 오파는 가속하는데, 순정 카메라는 같은 차를 계속 보고
# 세게 제동(-2.6) → '가속하다 급제동'이 팬텀 브레이크처럼 느껴짐. 잠깐 가속을 멈추고 기다린다(감속은 그대로).
LEAD_LOSS_NEAR = 35.0    # m, 이보다 가까운 앞차가 사라지면
LEAD_LOSS_JUMP = 15.0    # m, 앞차 거리가 한 번에 이만큼 멀어져도 '사라짐'으로 봄 (다른 먼 차로 바뀜)
LEAD_LOSS_HOLD = 1.5     # s, 가속 0으로 묶는 시간
LEAD_LOSS_RAMP = 1.0     # m/s^2 per s, 그다음 풀어 주는 속도


class LeadLossHold:
  """레이더는 0.05초마다 거리를 조금씩 멀리 옮기며 놓치기도 해서(22→24→38→50→79m), 최근 0.5초 중 가장 가까웠던
  거리와 비교한다."""
  WINDOW = 0.5  # s

  def __init__(self):
    self.recent: list[tuple[float, float]] = []  # (경과 시각, 거리)
    self.now = 0.0
    self.t = -1.0  # 사라진 뒤 지난 시간, 음수면 동작 안 함

  def update(self, dt: float, lead_present: bool, d_rel: float) -> float | None:
    """가속 상한(m/s^2)을 돌려준다. 제한이 없으면 None."""
    self.now += dt
    d = d_rel if lead_present and math.isfinite(d_rel) else None
    self.recent = [(t, x) for t, x in self.recent if self.now - t <= self.WINDOW]
    near = min((x for _, x in self.recent), default=None)
    lost = near is not None and near < LEAD_LOSS_NEAR and (d is None or d > near + LEAD_LOSS_JUMP)
    if lost:
      if self.t < 0.0 or self.t > LEAD_LOSS_HOLD:
        self.t = 0.0
      self.recent = []  # 한 번 잡았으면 같은 사라짐으로 다시 시작하지 않음
    elif d is not None and d < LEAD_LOSS_NEAR and self.t >= 0.0:
      self.t = -1.0  # 가까운 앞차를 다시 잡으면 평소 계산(앞차 따라가기)에 맡김
    if d is not None:
      self.recent.append((self.now, d))
    if self.t < 0.0:
      return None
    self.t += dt
    if self.t <= LEAD_LOSS_HOLD + 1e-6:
      return 0.0
    cap = max(self.t - LEAD_LOSS_HOLD, 0.0) * LEAD_LOSS_RAMP
    if cap > 2.0:
      self.t = -1.0
      return None
    return cap
