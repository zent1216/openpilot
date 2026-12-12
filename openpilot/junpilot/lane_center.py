"""준파일럿: 차로 가운데 맞추기 + 차로 위치 보정 (cm).

모델은 차로 안에서 늘 조금씩 한쪽(로그상 오른쪽 8~12cm)으로 붙어서 간다.
차선이 양쪽 다 또렷할 때 카메라가 차로 가운데에서 얼마나 벗어났는지 몇 초 평균으로 보고,
아주 작은 횡가속도(곡률)를 더해 천천히 되돌린다. 핸들 털림이 없게:
  - 위치는 1.5초 평균으로만 보고, 보정값은 초당 0.03 m/s² 이상 바뀌지 않으며 최대 0.18 m/s²
  - 차선이 흐리거나, 깜빡이·차선 변경·운전자 조향·급커브·저속이면 더 쌓지 않고 천천히 0으로 돌아감
'차로 위치 보정'(cm, + 왼쪽)은 목표 위치를 가운데에서 그만큼 옮긴다.
콤마4 렌즈가 차 가운데보다 운전석 쪽에 있으면, 렌즈가 가운데여도 차는 오른쪽에 있으니 + 로 맞춘다.
"""
import math

TAU = 1.5          # 위치 평균 시간(초)
KP = 0.15          # (m/s²)/m: 10cm 벗어나면 0.015 m/s²
KI = 0.03          # (m/s²)/(m·s): 10cm 벗어난 채면 1초에 0.003 m/s² 씩 쌓임
I_MAX = 0.15       # 적분 상한 (m/s²)
A_MAX = 0.18       # 전체 보정 상한 (m/s²)
A_RATE = 0.03      # 보정값 변화 상한 (m/s² / 초)
K_MAX = 0.0008     # 곡률 상한 (1/m) - 저속에서 과하게 꺾지 않게
MIN_V = 30 / 3.6   # 이 속도 아래에서는 쌓지 않음
MIN_PROB = 0.6     # 양쪽 차선 확신도
WIDTH = (2.6, 4.6) # 차로 폭 (m)
MAX_LAT = 2.0      # 모델 횡가속도가 이보다 크면(급커브) 쌓지 않음
MAX_ERR = 0.6      # 한 번에 이만큼 넘게 튀면 무시 (차선 변경·합류)
HOLD = 2.0         # 조건이 깨져도 이 시간 동안은 값 유지
DECAY = 0.03       # 그 뒤 0으로 돌아가는 속도 (m/s² / 초)
OFFSET_MAX = 0.15  # 차로 위치 보정 한계 (m)


def lane_position(left_y: float, right_y: float) -> tuple[float, float]:
  """(카메라 위치, 차로 폭). 위치는 차로 가운데 기준 오른쪽 +(m). left_y는 음수, right_y는 양수."""
  return -(left_y + right_y) / 2.0, right_y - left_y


class LaneCenter:
  def __init__(self):
    self.reset()
    # 주행 통계 (관리 화면 안내용): 맞추는 중일 때 평균 위치와 평균 보정값
    self.stat_n = 0
    self.stat_pos = 0.0
    self.stat_acc = 0.0

  def reset(self):
    self.pos_f: float | None = None
    self.i = 0.0
    self.acc = 0.0
    self.bad_t = 0.0

  def _toward(self, target: float, dt: float) -> None:
    step = A_RATE * dt
    self.acc += min(max(target - self.acc, -step), step)

  def update(self, dt: float, v: float, active: bool, enabled: bool, offset_m: float,
             left_y: float, right_y: float, left_p: float, right_p: float, model_curv: float,
             blinker: bool, lane_change: bool, pressed: bool) -> float:
    """더할 곡률(1/m, + 왼쪽)을 돌려준다."""
    if not active or not enabled:
      self.reset()
      return 0.0

    pos, width = lane_position(left_y, right_y)
    offset = min(max(offset_m, -OFFSET_MAX), OFFSET_MAX)
    err = pos + offset  # 목표: 가운데에서 왼쪽으로 offset → 오른쪽 + 기준으로 -offset
    good = (v >= MIN_V and left_p >= MIN_PROB and right_p >= MIN_PROB and WIDTH[0] <= width <= WIDTH[1]
            and not blinker and not lane_change and not pressed and abs(model_curv) * v * v <= MAX_LAT
            and (self.pos_f is None or abs(err - self.pos_f) <= MAX_ERR))

    if good:
      self.bad_t = 0.0
      a = min(dt / TAU, 1.0)
      self.pos_f = err if self.pos_f is None else self.pos_f + a * (err - self.pos_f)
      self.i = min(max(self.i + KI * self.pos_f * dt, -I_MAX), I_MAX)
      self._toward(min(max(KP * self.pos_f + self.i, -A_MAX), A_MAX), dt)
      self.stat_n += 1
      self.stat_pos += err
      self.stat_acc += self.acc
    else:
      self.bad_t += dt
      if self.bad_t > HOLD:
        self.pos_f = None
        step = DECAY * dt
        self.i += min(max(-self.i, -step), step)
        self._toward(0.0, dt)

    vv = max(v, 1.0)
    return min(max(self.acc / (vv * vv), -K_MAX), K_MAX)

  def stats(self) -> dict | None:
    if self.stat_n < 200:
      return None
    return {"n": self.stat_n, "pos_cm": round(self.stat_pos / self.stat_n * 100, 1),
            "acc": round(self.stat_acc / self.stat_n, 4)}


def describe(stats: dict | None, enabled: bool) -> str:
  """관리 화면에 보여 줄 최근 주행 상태 한 줄."""
  if not stats:
    return "아직 주행 기록이 부족해요. 차선이 또렷한 길을 몇 분 달리면 보여 드려요."
  pos = stats.get("pos_cm", 0.0)
  side = "오른쪽" if pos > 0 else "왼쪽"
  if enabled:
    if abs(pos) < 2:
      where = "목표 위치를 잘 지키고 있어요"
    else:
      where = f"목표보다 평균 {side}으로 {abs(pos):.0f}cm예요"
    acc = stats.get("acc", 0.0)
    pull = "" if abs(acc) < 0.005 else f" (모델이 {'오른쪽' if acc > 0 else '왼쪽'}으로 붙으려는 걸 되돌리는 중)"
    return f"최근 주행: {where}{pull}. 차가 아직 한쪽으로 붙어 보이면 위치 보정을 2~3cm씩 옮겨 보세요."
  if abs(pos) < 2:
    return "최근 주행: 카메라 기준으로 거의 가운데로 달렸어요."
  return f"최근 주행: 카메라가 차로 가운데보다 평균 {side}으로 {abs(pos):.0f}cm 붙어서 달렸어요. '차로 가운데 맞추기'를 켜 보세요."


def curvature_to_angle_deg(curv: float, wheelbase: float, steer_ratio: float) -> float:
  """시험용: 곡률을 핸들 각도(도)로 대략 바꾼다."""
  return math.degrees(math.atan(curv * wheelbase) * steer_ratio)
