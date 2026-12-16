"""준파일럿: 바깥 밝기 (보조 화면 밝기 자동 조절용, 12/15).

콤마4 넓은 도로 카메라의 노출값(%)×증폭값으로 바깥이 얼마나 어두운지 0(밝음)~1(어두움)로 낸다.
12/15 로그 기준: 밝은 낮 0.1~0.2, 낮의 터널·지하차도 8~13, 밤 11~19(증폭 1.3~1.7).
시간이 아니라 실제 밝기라 낮에 터널에 들어가도 바로 어두운 쪽으로 간다.
"""
import math

BRIGHT = 1.0   # 노출×증폭이 이 아래면 완전히 밝음
DARK = 8.0     # 이 위면 완전히 어두움
TAU = 1.5      # 초. 터널 들고 날 때 깜빡이지 않게 평균 (그래도 2~3초 안에 따라감)
STALE = 3.0    # 초. 카메라 값이 이만큼 안 오면 모름(-1) → 앱이 해 뜨고 지는 시간으로 돌아감


def darkness(exposure_pct: float, gain: float) -> float:
  x = max(exposure_pct, 0.0) * max(gain, 1.0)
  if x <= BRIGHT:
    return 0.0
  if x >= DARK:
    return 1.0
  return (math.log(x) - math.log(BRIGHT)) / (math.log(DARK) - math.log(BRIGHT))


class Ambient:
  def __init__(self):
    self.value: float | None = None
    self.t = -1e9

  def update(self, now: float, exposure_pct: float, gain: float):
    if not (math.isfinite(exposure_pct) and math.isfinite(gain)):
      return
    d = darkness(exposure_pct, gain)
    if self.value is None or now - self.t > STALE:
      self.value = d
    else:
      self.value += (d - self.value) * min((now - self.t) / TAU, 1.0)
    self.t = now

  def get(self, now: float) -> float:
    """0~1, 모르면 -1."""
    if self.value is None or now - self.t > STALE:
      return -1.0
    return round(self.value, 2)
