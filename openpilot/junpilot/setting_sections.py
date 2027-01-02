"""설정 묶음(카테고리): 관리 페이지와 앱의 설정 화면이 같은 기준으로 타일 메뉴를 만든다.

각 설정에 section(묶음 이름)을 붙여서 보낸다. 묶음 이름을 모르는 예전 앱은 그냥 한 목록으로 보여 준다.
"""

# (이름, 타일 제목, 타일에 보이는 한 줄 설명, 안쪽 화면 맨 위 안내)
CATEGORIES: list[tuple[str, str, str, str]] = [
  ("주행", "주행", "성향 · 차간거리 · 자동 감속 · 차로 가운데",
   "자주 쓰는 것만 모았어요. 나머지는 '고급 설정'에 있고, 평소엔 안 건드려도 돼요. "
   "직접 운전할 때 내 습관(커브 속도·차간거리·출발 가속)을 자동으로 배워서 맞춰 줘요."),
  ("기본", "기본", "오파 사용 · 단위 · 언어", ""),
  ("크루즈", "순정 크루즈", "차간거리 · 자동 조절",
   "차의 순정 스마트크루즈로 달릴 때만 쓰는 설정이에요. 롱컨을 켜 두면 쓰이지 않아서 잠겨요."),
  ("롱컨", "롱컨", "속도 자동 조절 · 가속 · 감속 · 차간 반응", ""),
  ("조향", "조향·커브", "차선 변경 · 커브 감속 · 회전", ""),
  ("내비", "내비·단속", "단속카메라 · 구간단속 감속", ""),
  ("감시", "운전자 감시", "카메라 알림 · 녹화", ""),
  ("학습", "자가 학습", "커브 · 단속 학습 · 주행 기록", ""),
  ("보정", "보정", "카메라 장착 · 차로 위치 · 속도",
   "카메라 장착 각도, 차로 안 좌우 위치, 커브 조향 양·시점, 표시 속도처럼 내 차와 장착 상태에 맞춰 조금씩 맞추는 값이에요. "
   "한 번에 조금씩 바꾸고 달려 본 뒤 다시 맞춰 주세요."),
]

CATEGORY_NAMES = [c[0] for c in CATEGORIES]

# '고급 설정' 타일 안으로 들어가는 묶음 (주행·기본만 바로 보임)
ADVANCED = [n for n in ("크루즈", "롱컨", "조향", "내비", "감시", "학습", "보정")]

SECTION_OF: dict[str, str] = {
  "cruise_style": "주행", "long_gap": "주행", "long_gap_start": "주행", "auto_slow": "주행", "center_learn": "주행", "style_learn": "주행", "steer_stock": "보정", "op1_first": "주행", "inner_guard": "주행",
  # 순정(오픈파일럿) 설정
  "OpenpilotEnabledToggle": "기본", "IsLdwEnabled": "기본", "IsMetric": "기본",
  "DisengageOnAccelerator": "기본", "LanguageSetting": "기본",
  "AlphaLongitudinalEnabled": "롱컨",
  "AlwaysOnDM": "감시", "RecordFront": "감시", "RecordAudio": "감시",
  # 준파일럿 설정
  "cruise_auto": "롱컨", "ready_only": "기본",
  "follow_gap": "크루즈", "auto_gap": "크루즈", "cruise_learn": "학습",
  "long_accel": "롱컨", "long_decel": "롱컨", "jp_slow_extra": "롱컨", "lead_slowdown": "롱컨", "cutin_slowdown": "롱컨", "stop_finish": "롱컨",
  "lane_change_mode": "조향", "curve_slowdown": "조향", "turn_yield_kph": "조향", "quick_yield": "조향", "big_turn_test": "조향", "close_lead_center": "조향",
  "navi_slowdown": "내비", "nmirror": "내비", "navi_margin": "내비",
  "op_dm_alerts": "감시",
  "shadow_log": "학습", "curve_learn": "학습",
  "curve_steer": "보정", "steer_timing": "보정", "speed_cal": "보정", "lane_center": "보정", "lane_offset": "보정", "cam_height_fix": "보정",
}


def section_of(key: str) -> str:
  return SECTION_OF.get(key, "기본")


STOCK_ONLY = "크루즈"  # 순정 크루즈로 달릴 때만 쓰는 묶음. 롱컨을 켜 두면 잠근다
LOCK_NOTE = "롱컨을 쓰는 중이라 쓰이지 않아요"


def categories_payload(op_long: bool = False) -> list[dict]:
  out = []
  for n, t, s, d in CATEGORIES:
    c = {"name": n, "title": t, "sub": s, "desc": d, "advanced": n in ADVANCED}
    if n == STOCK_ONLY and op_long:
      c.update(locked=True, sub=LOCK_NOTE)
    out.append(c)
  return out
