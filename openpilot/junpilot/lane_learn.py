"""준파일럿: 차로 가운데 학습 (12/15 새로 설계).

목표는 하나: 직진이든 커브든 차가 차로 정중앙으로 가는 것. 핸들을 몇 도 꺾었는지는 보지 않는다.

1) 상황 나누기: 직진 / 왼쪽·오른쪽 커브(완만·보통·급함) × 속도(40 아래, 40~70, 70 위) = 21칸
2) 오파가 스스로 갈 때도 계속 본다: 차로 가운데에서 얼마나, 어느 쪽으로 벗어나는지(조금 앞을 내다본 위치 포함)
3) 칸마다 '가운데로 가려면 더해야 할 옆 가속도'를 천천히 쌓아서 기억하고(다음 주행에도 씀), 그 칸에 들어가면 바로 쓴다
4) 운전자가 핸들을 잡으면: 잡기 직전 1.5초 동안 차가 가운데에서 크게 벗어나 있었으면 그 칸을 '위험했던 곳'으로 보고 한 번에 크게 고친다
5) 스스로 검사: 보정을 쓰기 시작한 뒤 오히려 가운데에서 더 벗어나면 그 칸 값을 절반으로 줄이고 배우는 속도도 낮춘다
6) 안전: 보정 크기 상한, 바뀌는 속도 상한, 차선이 흐리거나 깜빡이·차선 변경·저속이면 쌓지 않고 천천히 0으로
7) 칸 경계 (12/16 수정): 칸을 딱 잘라 고르면 경계 근처에서 1.5초마다 칸이 바뀌며 보정이 뒤집혀 핸들이 좌우로 흔들림
   (12/16 09:26~27, 30km/h·반경 500m 커브: 직진 칸 +1.2·커브 칸 -1.2 (곡률 1/1000) 사이를 오감, 핸들 ±3도).
   → 경계 근처에서는 이웃 칸을 곡률·속도 비율로 섞어 쓰고 배울 때도 그 비율로 나눠 쌓음. 칸 고르는 곡률은 1초 평균.
   저속에서는 같은 옆 가속도도 핸들 각도로 크게 나오므로 곡률 상한을 속도에 따라 낮추고, 곡률 변화 속도도 제한

부호 (오파 규칙, 12/15 실차 로그로 확인): 차선 y + = 오른쪽, 곡률 + = 오른쪽으로 도는 것
(controlsd: curvature = -VM(조향각), 조향각 + = 왼쪽). 위치 오차 + = 차가 가운데보다 오른쪽.
칸에 기억하는 보정 가속도(c, acc) + = 왼쪽으로 미는 것 → 오파에 넘기는 곡률은 -acc/v².
"""
import math
from collections import deque

# 상황 칸
CURV_EDGES = (0.002, 0.006, 0.015)   # 1/m. 반경 약 500m 아래부터 커브, 167m·67m 경계
SPEED_EDGES = (40 / 3.6, 70 / 3.6)

# 학습·제어 값
MIN_V = 10 / 3.6          # 이 속도 아래에서는 쌓지 않음 (12/25: 25 → 10, 정체에서 0.2m 왼쪽으로 붙음)
MIN_PROB = 0.6            # 양쪽 차선 확신도
WIDTH = (2.2, 4.6)        # 차로 폭 (m). 12/25: 로그의 35%가 2.5m보다 좁게 보여 아예 안 배우고 있었음
PREVIEW_T = 0.6           # 앞을 내다보는 시간 (초): 커브에서 안쪽으로 파고드는 걸 미리 봄
PREVIEW_X = (5.0, 25.0)   # 내다보는 거리 범위 (m)
TAU = 0.8                 # 위치 평균 시간 (초)
KP = 0.30                 # (m/s²)/m: 지금 벗어난 만큼 바로 되돌리는 몫 (10cm → 0.03)
KI = 0.05                 # (m/s²)/(m·s): 칸에 쌓는 속도 (30cm 벗어난 채 20초 → 0.3)
KI_CURVE = 0.15           # 커브 칸은 한 번 지나는 시간이 짧아 3배 빠르게 (12/15 로그: 오른쪽 커브에서 안쪽 50~77cm)
UNLEARN = 3.0             # 넘어갔을 때 되돌리는 속도 배율
C_MAX = 0.8               # 칸에 기억하는 보정 상한 (m/s²)
A_MAX = 1.0               # 전체 보정 상한 (m/s²)
A_RATE = 0.5             # 보정 변화 상한 (m/s² / 초): 커브에 들어갈 때 기억한 값으로 2초 안에
K_MAX = 0.004             # 더하는 곡률 상한 (1/m). 0.002면 50km/h에서 0.4m/s²밖에 못 밀어 커브에서 부족했음
# 칸 섞기: 곡률 경계 ±EDGE_BLEND 비율, 속도 경계 ±SPEED_BLEND 안에서 이웃 칸과 섞음
EDGE_BLEND = 0.35
SPEED_BLEND = 6 / 3.6
CURV_TAU = 1.0            # 칸 고르는 곡률 평균 시간 (초)
# 저속 곡률 상한 (속도 km/h → 1/m): 15km/h까지 0.0012 (핸들 약 3도), 25~30km/h는 0.0008 (약 2도).
# 12/25: 1.0 모델이 25km/h 아래에서 왼쪽으로 0.0006~0.002만큼 당겨 예전 상한 0.0004로는 못 이김.
# 30km/h 근처는 12/16에 흔들렸던 곳이라 낮게 유지
K_LIMIT_BP = (15 / 3.6, 25 / 3.6, 30 / 3.6, 40 / 3.6, 60 / 3.6)
K_LIMIT_V = (0.0012, 0.0008, 0.0008, 0.0012, K_MAX)
K_RATE = 0.002            # 더하는 곡률이 커지는 속도 상한 (1/m 초당). 줄어드는 쪽은 K_RATE_DOWN
K_RATE_DOWN = 0.01
MAX_JUMP = 0.6            # 위치가 한 번에 이만큼 튀면(차선 변경·합류·차선 오인식) 무시
HOLD = 1.5                # 조건이 깨져도 이만큼은 보정 유지
DECAY = 0.5               # 그 뒤 보정이 0으로 돌아가는 속도 (m/s² / 초)
PRESS_DECAY = 2.0         # 운전자가 핸들을 잡으면 보정을 이 속도로 바로 뺀다 (12/15 20:40 좌회전 때 핸들이 버팀)
TURN_CURV = 0.02          # 1/m (반경 50m). 이보다 급한 곳(교차로 회전·램프)은 차선 기준 보정을 하지 않는다
# 운전자가 핸들을 잡았을 때
PRESS_LOOKBACK = 1.5      # 초
PRESS_MIN_ERR = 0.20      # m, 잡기 직전 평균 오차가 이보다 크면 '오파가 가운데를 못 잡은 곳'
PRESS_GAIN = 0.25         # 한 번에 칸에 더하는 양 (m/s² / m): 40cm → 0.1 (12/25: 0.5는 몇 번 잡으면 끝까지 차서 줄임)
PRESS_COOLDOWN = 3.0      # 같은 잡기를 여러 번 세지 않게
# 스스로 검사
CHECK_MIN = 3000          # 이만큼(100Hz로 30초) 쌓여야 비교
CHECK_APPLY = 0.05        # 칸 보정이 이보다 크면 '쓰는 중'
CHECK_WORSE = 1.15        # 쓰는 중 평균 오차가 기준의 이만큼 넘게 커지면
CHECK_MARGIN = 0.03       # m
GAIN_MIN = 0.25
# 차선이 끊겼을 때 (12/25): 예전에는 1.5초 뒤 보정이 0으로 풀려서 그 구간에서 다시 왼쪽으로 붙었음
WIDTH_TAU = 2.0           # 두 줄이 다 보일 때 차로 폭을 기억하는 평균 시간 (초)
ONE_LINE_MAX_T = 10.0     # 한 줄만 보일 때 기억한 폭을 믿는 시간 (로그 확인: 10초 전 폭으로 가운데 오차 중앙 4cm, 90% 18cm)
ONE_LINE_ERR = 0.35       # m. 한 줄로 잰 오차는 이만큼까지만 믿음 (차로가 넓어지는 합류·분기)
ONE_LINE_FADE = 0.5       # 처음엔 두 줄과 같게, 끝날 때는 이 비율까지 줄여 씀
NO_LINE_MAX_T = 8.0       # 두 줄 다 안 보일 때 배운 값을 유지하는 시간 (직진만)
NO_LINE_A = 0.15          # m/s². 차선 없이 유지하는 보정 상한 (안 보이는 채로 세게 밀지 않게)
NO_LINE_ACC = 0.45         # m/s². 저속은 모델 곡률이 잔잔하게 흔들려도 0.002를 쉽게 넘음 → 도는 세기(v²·곡률)로도 봐서 직진을 커브로 착각하지 않게
NO_LINE_CURV_MAX = 0.008  # 1/m. 아무리 느려도 이보다 굽으면 커브
NO_LINE_CURV = 0.002      # 1/m. 이보다 굽은 곳에서는 차선 없이 유지하지 않음

VERSION = 5  # 12/15 부호 수정(2), 12/16 칸 섞기(3), 12/25(4·5): 1.0 이전 값 버림, 저속에서 학습값이 끝까지 쌓이던 것 수정


def _interp(x, xp, fp):
  if x <= xp[0]:
    return fp[0]
  for i in range(1, len(xp)):
    if x <= xp[i]:
      t = (x - xp[i - 1]) / (xp[i] - xp[i - 1])
      return fp[i - 1] + t * (fp[i] - fp[i - 1])
  return fp[-1]


def k_limit(v: float) -> float:
  return _interp(v, K_LIMIT_BP, K_LIMIT_V)


def _axis_weights(x: float, edges, blend_of) -> list[tuple[int, float]]:
  """x가 들어가는 칸 번호와 비율. 경계 ±blend 안이면 이웃 두 칸을 직선으로 섞음."""
  for i, e in enumerate(edges):
    lo, hi = e - blend_of(e), e + blend_of(e)
    if x < lo:
      return [(i, 1.0)]
    if x < hi:
      w = (x - lo) / (hi - lo)
      return [(i, 1.0 - w), (i + 1, w)]
  return [(len(edges), 1.0)]


def bin_weights(curv: float, v: float) -> list[tuple[str, float]]:
  """상황 칸과 섞는 비율 (합 1). 경계에서 멀면 bin_key 하나(1.0)."""
  side = 'R' if curv > 0 else 'L'
  cw = _axis_weights(abs(curv), CURV_EDGES, lambda e: e * EDGE_BLEND)
  sw = _axis_weights(v, SPEED_EDGES, lambda e: SPEED_BLEND)
  out = []
  for ci, a in cw:
    for si, b in sw:
      if a * b > 0.0:
        out.append((f"S{si}" if ci == 0 else f"{side}{ci}s{si}", a * b))
  return out


def bin_key(curv: float, v: float) -> str:
  """상황 칸 이름. 예: S1(직진, 40~70), L3s2(왼쪽 급커브, 70 위)."""
  si = sum(v >= e for e in SPEED_EDGES)
  a = abs(curv)
  if a < CURV_EDGES[0]:
    return f"S{si}"
  ci = 1 + sum(a >= e for e in CURV_EDGES[1:])
  return f"{'R' if curv > 0 else 'L'}{ci}s{si}"  # 오파 곡률 + = 오른쪽 커브


def bin_name(key: str) -> str:
  speed = ["40km/h 아래", "40~70km/h", "70km/h 위"]
  if key[0] == "S":
    return f"직진 {speed[int(key[1])]}"
  side = "왼쪽" if key[0] == "L" else "오른쪽"
  sharp = ["", "완만한", "보통", "급한"][int(key[1])]
  return f"{side} {sharp} 커브 {speed[int(key.split('s')[1])]}"


def _y_at(xs, ys, x: float) -> float:
  """차선 점들(x 앞쪽 거리, y 오른쪽 +)에서 x 지점의 y. 점이 없으면 nan."""
  n = min(len(xs), len(ys))
  if n == 0:
    return math.nan
  if n == 1 or x <= xs[0]:
    return float(ys[0])
  for i in range(1, n):
    if xs[i] >= x:
      x0, x1 = xs[i - 1], xs[i]
      t = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
      return float(ys[i - 1] + t * (ys[i] - ys[i - 1]))
  return float(ys[n - 1])


def lane_error(left_x, left_y, right_x, right_y, v: float, curv: float = 0.0, *, single: bool = False) -> tuple[float, float]:
  """(위치 오차 m, 차로 폭 m). 오차는 지금 위치와 조금 앞 위치의 평균, + = 차가 가운데보다 오른쪽.

  curv: 지금 도는 곡률(+ 오른쪽). 앞 위치는 '이대로 돌면 도착할 곳'과 차로 가운데를 비교한다.
  12/25 전에는 차가 똑바로 간다고 보고 비교해서, 커브에서 길이 휜 만큼을 '가운데에서 벗어남'으로 잘못 읽고
  안쪽으로 밀었음 (15m 앞·반경 200m면 56cm)."""
  xp = min(max(v * PREVIEW_T, PREVIEW_X[0]), PREVIEW_X[1])
  l0, r0 = _y_at(left_x, left_y, 0.0), _y_at(right_x, right_y, 0.0)
  lp, rp = _y_at(left_x, left_y, xp), _y_at(right_x, right_y, xp)
  e0 = -(l0 + r0) / 2.0
  ep = curv * xp * xp / 2.0 - (lp + rp) / 2.0
  # 한 줄 추정은 같은 배열을 양쪽에 전달한다. 두 줄일 때만 전방 폭을 검사한다.
  width = r0 - l0
  if not single and not WIDTH[0] <= rp - lp <= WIDTH[1]:
    width = math.nan
  return 0.5 * (e0 + ep), width


def _new_bin() -> dict:
  # c: 기억한 보정(m/s²), g: 배우는 속도 배율, n: 쌓인 시간(프레임)
  # base_*: 보정을 거의 안 쓸 때 오차, use_*: 보정을 쓰는 중 오차 (스스로 검사용)
  return {"c": 0.0, "g": 1.0, "n": 0, "press": 0, "cut": 0,
          "base_n": 0, "base_abs": 0.0, "use_n": 0, "use_abs": 0.0, "err_sum": 0.0}


class LaneLearn:
  def __init__(self, data: dict | None = None):
    self.bins: dict[str, dict] = {}
    ver = data.get("v") if isinstance(data, dict) else None
    if ver == VERSION and isinstance(data.get("bins"), dict):
      for k, b in data["bins"].items():
        nb = _new_bin()
        nb.update({kk: b[kk] for kk in nb if kk in b})
        self.bins[k] = nb
    self.acc = 0.0
    self.err_f: float | None = None
    self.bad_t = 0.0
    self.hist: deque = deque()      # (t, key, err) 핸들 잡기 직전 상황 보기용
    self.t = 0.0
    self.press_prev = False
    self.press_cool = 0.0
    self.key = ""
    self.curv_f: float | None = None
    self.k_out = 0.0
    self.dirty = False
    self.width_f: float | None = None   # 최근 두 줄이 보였을 때 차로 폭
    self.one_t = 1e9                    # 두 줄이 마지막으로 다 보인 뒤 지난 시간
    self.one_y: float | None = None     # 한 줄만 볼 때 직전 위치 오차 (다른 줄로 바뀌면 튀는 것 확인)

  def to_dict(self) -> dict:
    return {"v": VERSION, "bins": self.bins}

  def reset_bins(self):
    self.bins = {}
    self.dirty = True

  def _toward(self, target: float, dt: float):
    step = A_RATE * dt
    self.acc += min(max(target - self.acc, -step), step)

  def _bin(self, key: str) -> dict:
    b = self.bins.get(key)
    if b is None:
      b = self.bins[key] = _new_bin()
    return b

  def _mix(self, weights) -> float:
    """지금 상황 칸들에 기억한 보정 (새 칸을 만들지 않음)."""
    return sum(w * self.bins[k]["c"] for k, w in weights if k in self.bins)

  def _one_line(self, lx, ly, rx, ry, lp: float, rp: float, v: float, curv: float) -> float | None:
    """한 줄만 또렷할 때 기억한 차로 폭으로 짐작한 위치 오차 (+ = 차가 오른쪽). 못 믿으면 None."""
    if self.width_f is None or self.one_t > ONE_LINE_MAX_T or (lp >= MIN_PROB) == (rp >= MIN_PROB):
      return None
    half = self.width_f / 2.0
    if lp >= MIN_PROB:
      y = [float(a) + half for a in ly]
      e, _ = lane_error(lx, y, lx, y, v, curv, single=True)
    else:
      y = [float(a) - half for a in ry]
      e, _ = lane_error(rx, y, rx, y, v, curv, single=True)
    # 보이던 줄이 옆 차로 줄로 바뀌면 위치가 튄다 → 두 줄이 다시 보일 때까지 쓰지 않음
    if not math.isfinite(e) or (self.one_y is not None and abs(e - self.one_y) > ONE_LINE_ERR):
      self.width_f = None
      return None
    self.one_y = e
    return e

  def _on_press(self):
    """운전자가 핸들을 잡은 순간: 직전 1.5초에 크게 벗어나 있던 칸을 한 번에 고친다."""
    if self.press_cool > 0.0 or not self.hist:
      return
    t0 = self.t - PRESS_LOOKBACK
    rec = [(k, e) for (t, k, e) in self.hist if t >= t0]
    if len(rec) < 20:
      return
    keys = {}
    for k, e in rec:
      keys.setdefault(k, []).append(e)
    key, errs = max(keys.items(), key=lambda kv: len(kv[1]))
    mean = sum(errs) / len(errs)
    if abs(mean) < PRESS_MIN_ERR:
      return
    b = self._bin(key)
    b["c"] = min(max(b["c"] + PRESS_GAIN * mean * b["g"], -C_MAX), C_MAX)
    b["press"] += 1
    self.press_cool = PRESS_COOLDOWN
    self.dirty = True

  def _check(self, b: dict, err: float):
    """스스로 검사: 보정을 쓰는 중인데 오히려 가운데에서 더 벗어나면 줄인다."""
    if abs(b["c"]) < CHECK_APPLY:
      b["base_n"] += 1
      b["base_abs"] += (abs(err) - b["base_abs"]) / min(b["base_n"], CHECK_MIN)
      return
    b["use_n"] += 1
    b["use_abs"] += (abs(err) - b["use_abs"]) / min(b["use_n"], CHECK_MIN)
    if b["base_n"] >= CHECK_MIN and b["use_n"] >= CHECK_MIN and b["use_abs"] > b["base_abs"] * CHECK_WORSE + CHECK_MARGIN:
      b["c"] *= 0.5
      b["g"] = max(b["g"] * 0.5, GAIN_MIN)
      b["cut"] += 1
      b["use_n"] = 0
      b["use_abs"] = 0.0

  def update(self, dt: float, v: float, active: bool, enabled: bool, model_curv: float,
             left_x, left_y, right_x, right_y, left_p: float, right_p: float,
             blinker: bool, lane_change: bool, pressed: bool, learn: bool = True) -> float:
    """더할 곡률(1/m, 오파 규칙: + 오른쪽). learn=False: 짐작한 차선이라 되돌리기만 하고 칸에는 쌓지 않음."""
    self.t += dt
    self.press_cool = max(self.press_cool - dt, 0.0)
    if not active or not enabled:
      self.acc, self.err_f, self.bad_t = 0.0, None, 0.0
      self.curv_f, self.k_out = None, 0.0
      self.width_f, self.one_t, self.one_y = None, 1e9, None
      self.hist.clear()
      self.press_prev = pressed
      return 0.0

    path_curv = model_curv + self.k_out if math.isfinite(model_curv) else 0.0
    err, width = lane_error(left_x, left_y, right_x, right_y, v, path_curv)
    # 칸 고르는 곡률은 1초 평균 (보정이 핸들을 흔들면 모델 곡률도 흔들리고, 그게 다시 칸을 바꾸는 고리를 끊음)
    if math.isfinite(model_curv):
      self.curv_f = model_curv if self.curv_f is None else self.curv_f + min(dt / CURV_TAU, 1.0) * (model_curv - self.curv_f)
    curv_sel = self.curv_f if self.curv_f is not None else 0.0
    weights = bin_weights(curv_sel, v)
    key = max(weights, key=lambda kw: kw[1])[0]
    self.key = key
    probs_ok = 0. <= left_p <= 1. and 0. <= right_p <= 1.
    pair = left_p >= MIN_PROB and right_p >= MIN_PROB
    geometry_ok = math.isfinite(err) and WIDTH[0] <= width <= WIDTH[1]
    lines_ok = (probs_ok and pair and geometry_ok
                and (self.err_f is None or abs(err - self.err_f) <= MAX_JUMP))

    if lines_ok:
      self.width_f = width if self.width_f is None or self.one_t > ONE_LINE_MAX_T else self.width_f + min(dt / WIDTH_TAU, 1.0) * (width - self.width_f)
      self.one_t, self.one_y = 0.0, err
    else:
      self.one_t += dt
    one_err = None if lines_ok else self._one_line(left_x, left_y, right_x, right_y, left_p, right_p, v, path_curv)
    # 평균 곡률이 직진에 머무는 진입 구간도 포함한다. 신뢰할 수 있는 두 줄이
    # 다시 들어오기 전에는 커브가 끝나도 이전 차로의 직진 보정을 되살리지 않는다.
    no_line_curv = min(max(NO_LINE_CURV, NO_LINE_ACC / max(v, 1.0) ** 2), NO_LINE_CURV_MAX)
    curve = not math.isfinite(model_curv) or max(abs(model_curv), abs(curv_sel)) >= no_line_curv
    release = (blinker or lane_change or not probs_ok or (pair and not geometry_ok)
               or (not lines_ok and one_err is None and curve))
    if release:
      self.width_f, self.one_t, self.one_y = None, 1e9, None
      self.hist.clear()

    # 차로를 잃거나 바꾸는 순간의 개입은 이전 차로에 학습하지 않는다.
    turning = abs(model_curv) > TURN_CURV
    if pressed and not self.press_prev and not release and not turning and learn:
      self._on_press()
    self.press_prev = pressed

    good = lines_ok and v >= MIN_V and not blinker and not lane_change and not pressed and not turning
    if lines_ok and v >= MIN_V and not blinker and not lane_change and not turning:
      self.hist.append((self.t, key, err))
    while self.hist and self.hist[0][0] < self.t - PRESS_LOOKBACK - 0.5:
      self.hist.popleft()

    decaying = False
    if good:
      self.bad_t = 0.0
      a = min(dt / TAU, 1.0)
      self.err_f = err if self.err_f is None else self.err_f + a * (err - self.err_f)
      c_mix = 0.0
      c_lim = min(C_MAX, k_limit(v) * max(v, 5.0) ** 2)
      for k, w in weights:
        bk = self._bin(k)
        ki = KI if k[0] == "S" else KI_CURVE
        # 저속은 핸들 상한 때문에 실제로 낼 수 있는 힘이 작다. 그 이상 쌓으면 속도가 붙을 때 한꺼번에 풀려 나옴 (12/25)
        step = ki * bk["g"] * w * self.err_f * dt
        if step * bk["c"] < 0.0:  # 배운 값이 지나쳐 반대쪽으로 넘어갔으면 더 빨리 되돌린다 (12/25)
          step *= UNLEARN
        if learn and not (step * bk["c"] > 0.0 and abs(bk["c"]) >= c_lim):
          bk["c"] = min(max(bk["c"] + step, -C_MAX), C_MAX)
        c_mix += w * bk["c"]
      if learn:
        b = self._bin(key)
        b["n"] += 1
        b["err_sum"] += err
        self._check(b, err)
        self.dirty = True
      self._toward(min(max(c_mix + KP * self.err_f, -A_MAX), A_MAX), dt)
    elif pressed or turning or release:
      decaying = True
      # 차로 신뢰가 깨지면 유지 시간 없이 해제. 운전자 개입과 급회전은 기존 빠른 해제 유지.
      self.err_f = None
      self.bad_t = HOLD
      step = (PRESS_DECAY if pressed or turning else DECAY) * dt
      self.acc += min(max(-self.acc, -step), step)
    elif one_err is not None and v >= MIN_V and not blinker and not lane_change:
      # 한 줄만 보임: 기억한 차로 폭으로 가운데를 짐작해 계속 되돌린다. 짐작이므로 칸에는 쌓지 않음
      self.bad_t = 0.0
      e = min(max(one_err, -ONE_LINE_ERR), ONE_LINE_ERR)
      self.err_f = e if self.err_f is None else self.err_f + min(dt / TAU, 1.0) * (e - self.err_f)
      trust = 1.0 - (1.0 - ONE_LINE_FADE) * self.one_t / ONE_LINE_MAX_T
      self._toward(min(max(self._mix(weights) + KP * trust * self.err_f, -A_MAX), A_MAX), dt)
    elif (v >= MIN_V and not blinker and not lane_change and self.one_t <= NO_LINE_MAX_T and not curve
          and max(left_p, right_p) < MIN_PROB):
      # 두 줄 다 안 보임(직진): 위치를 모르니 지금 벗어난 몫은 빼고, 배운 치우침만 유지
      self.err_f = None
      self.bad_t = 0.0
      self._toward(min(max(self._mix(weights), -NO_LINE_A), NO_LINE_A), dt)
    else:
      self.bad_t += dt
      if self.bad_t >= HOLD:
        decaying = True
        self.err_f = None
        # 차선이 흐리거나 깜빡이·차선 변경·저속: 위치를 확인할 수 없으니 보정을 천천히 0으로
        step = DECAY * dt
        self.acc += min(max(-self.acc, -step), step)

    vv = max(v, 5.0)
    lim = k_limit(v)
    target = min(max(-self.acc / (vv * vv), -lim), lim)  # acc + = 왼쪽으로 → 오파 곡률은 음수
    # 감속 시 1/v² 때문에 풀고 있는 보정 곡률이 오히려 커지지 않도록 한다.
    if decaying:
      target = min(max(target, min(0., self.k_out)), max(0., self.k_out))
    # 곡률 변화 속도 제한: 커지는 쪽은 천천히, 0 쪽으로 줄어드는 쪽은 빠르게 (운전자와 다투지 않게)
    shrinking = abs(target) < abs(self.k_out) and target * self.k_out >= 0.0
    step = (K_RATE_DOWN if shrinking or pressed or turning else K_RATE) * dt
    self.k_out += min(max(target - self.k_out, -step), step)
    return self.k_out

  def stats(self) -> list[dict]:
    """관리 화면용: 칸마다 평균 위치·기억한 보정·잡은 횟수."""
    out = []
    for k in sorted(self.bins):
      b = self.bins[k]
      if b["n"] < 500:
        continue
      out.append({"key": k, "name": bin_name(k), "sec": round(b["n"] / 100), "c": round(b["c"], 3),
                  "pos_cm": round(b["err_sum"] / b["n"] * 100, 1),
                  "now_cm": round((b["use_abs"] if b["use_n"] else b["base_abs"]) * 100, 1),
                  "press": b["press"], "cut": b["cut"]})
    return out


def describe(data: dict | None, enabled: bool) -> str:
  if not enabled:
    return "꺼져 있어요."
  rows = LaneLearn(data).stats()
  if not rows:
    return "배우는 중이에요. 차선이 또렷한 길을 몇 분 달리면 상황별 결과가 보여요."
  worst = max(rows, key=lambda r: r["now_cm"])
  presses = sum(r["press"] for r in rows)
  return (f"{len(rows)}가지 상황을 배웠어요. 가운데에서 가장 많이 벗어나는 곳: {worst['name']} 평균 {worst['now_cm']:.0f}cm"
          + (f" · 핸들로 고친 {presses}번을 반영했어요" if presses else ""))
