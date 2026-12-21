"""주행 중 바꿀 수 있는 설정 (12/21).

설정마다 바꿀 수 있는 때를 정한다:
  "drive": 주행 중에도 바로 (차 움직임에 영향 없음: 표시·기록·학습, 다음 시동/크루즈부터 쓰는 값)
  "stop":  N단이나 P단으로 멈춰 있을 때 (가감속·차선 변경이 달라지는 것: 달리는 중에 바뀌면 갑자기 달라질 수 있음)
  그 밖(조향 보정, 운전자 감시, 오파 공식 설정, 업데이트·재부팅·판 바꾸기)은 지금처럼 시동이 꺼졌거나 P단에 멈춰 있을 때만.
바뀐 값은 각 프로그램이 1초마다 다시 읽어서 적용한다.
"""

DRIVE = frozenset({
  "speed_cal", "shadow_log", "style_learn", "cruise_learn", "curve_learn",
  "long_gap_start", "follow_gap", "nmirror", "navi_margin",
})
STOP = frozenset({
  "cruise_style", "cruise_auto", "auto_slow", "navi_slowdown", "auto_gap",
  "long_accel", "long_decel", "lead_slowdown", "cutin_slowdown", "curve_slowdown", "jp_slow_extra",
  "lane_change_mode", "turn_yield_kph",
})

# 지금 상태: 바꿀 수 있는 범위가 넓은 순서
LEVEL_ALL = "all"      # 시동 꺼짐 또는 P단 정차: 전부
LEVEL_STOP = "stop"    # N단 정차: drive + stop
LEVEL_DRIVE = "drive"  # 달리는 중: drive만

HINT = {
  "drive": "주행 중에도 바꿀 수 있어요",
  "stop": "N단이나 P단에 멈추면 바꿀 수 있어요",
  "park": "P단에 멈추거나 시동을 끄면 바꿀 수 있어요",
}


def when(key: str) -> str:
  if key in DRIVE:
    return "drive"
  if key in STOP:
    return "stop"
  return "park"


def level(onroad: bool, parked: bool, stopped_n: bool) -> str:
  if not onroad or parked:
    return LEVEL_ALL
  if stopped_n:
    return LEVEL_STOP
  return LEVEL_DRIVE


def allowed(key: str, lvl: str) -> bool:
  w = when(key)
  if lvl == LEVEL_ALL:
    return True
  if lvl == LEVEL_STOP:
    return w in ("drive", "stop")
  return w == "drive"
