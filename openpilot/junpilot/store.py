"""준파일럿 설정 저장소 (/data/junpilot 아래 JSON 파일).

공식 Params 목록을 건드리지 않도록 준파일럿 전용 값은 여기 저장한다.
"""
import json
import os
import tempfile
import threading

from openpilot.common.hardware import PC


def data_dir() -> str:
  d = os.getenv("JUNPILOT_DIR")
  if d is None:
    d = os.path.expanduser("~/.comma/junpilot") if PC else "/data/junpilot"
  os.makedirs(d, exist_ok=True)
  return d


# 준파일럿 자체 설정. ready=False 항목은 아직 저장만 되고 동작에는 반영되지 않음
JUNPILOT_SETTINGS = {
  "cruise_auto": {"type": "bool", "default": True, "label": "크루즈 속도 자동 조절", "ready": True},
  "auto_slow": {"type": "bool", "default": True, "label": "단속·커브에서 자동으로 속도 줄이기", "ready": True},
  "shadow_log": {"type": "bool", "default": True, "label": "주행 습관 기록 (내 운전 학습용, 1초에 10번 가볍게)", "ready": True},
  "style_learn": {"type": "bool", "default": True, "label": "내 운전 따라 배우기 (직접 운전할 때)", "ready": True},
  "cruise_style": {"type": "choice", "default": 1, "choices": ["부드럽게", "보통", "빠르게"], "label": "주행 성향", "ready": True},
  "follow_gap": {"type": "choice", "default": 0, "choices": ["그대로 두기", "1단 (가깝게)", "2단", "3단", "4단 (멀게)"],
                 "label": "크루즈 켤 때 차간거리 단계", "ready": True},
  "auto_gap": {"type": "bool", "default": True, "label": "앞차·속도에 따라 차간거리 자동 조절", "ready": True},
  "navi_slowdown": {"type": "bool", "default": True, "label": "단속카메라·구간단속 감속", "ready": True},
  "nmirror": {"type": "bool", "default": False, "label": "폰 내비 단속 정보 사용", "ready": True},
  "navi_margin": {"type": "int", "default": 0, "min": -5, "max": 10, "label": "단속 속도 여유 (km/h)", "ready": True},
  # 0=사용 안 함, 1=수동(핸들을 밀어서), 2~4=깜빡이 1~3초 후 자동
  "ready_only": {"type": "bool", "default": True, "label": "계기판 READY일 때만 주행 모드 (키온일 땐 정차)", "ready": True},
  "lane_change_mode": {"type": "choice", "default": 1,
                       "choices": ["사용 안 함", "수동 (핸들을 밀어서 변경)", "깜빡이 1초 후", "깜빡이 2초 후", "깜빡이 3초 후"],
                       "label": "차선 변경", "ready": True},
  # 1.0 판: 롱컨에서는 커브·앞차 흐름·끼어들기 속도를 주행 모델이 정함. 켜면 준파일럿 감속도 같이 씀 (더 느린 쪽, 비교용)
  "jp_slow_extra": {"type": "bool", "default": False, "label": "롱컨: 준파일럿 커브·앞차·끼어들기 감속도 같이 쓰기 (비교용)",
                    "ready": True},
  "curve_slowdown": {"type": "int", "default": 2, "min": 0, "max": 3, "label": "커브 감속 (0=끔, 3=많이)", "ready": True},
  # 순정 조향: 켜 두면 아래 조향 보정(커브 조향 양·시점, 커브 자가 학습 배율·미리 꺾기, 앞차 근접 중앙 유지,
  # 차로 가운데 맞추기·위치 보정)을 모두 끄고 모델 조향을 그대로 쓴다 (12/15 커브 안쪽·직진 오른쪽 쏠림 신고)
  # 넥스트 전용 (12/17): 켜면 1.0 모델과 겹치는 우리 조향 보정을 모두 끔 (junpilot/op_first.py). 다음 시동부터 완전히 적용
  "op1_first": {"type": "bool", "default": False, "label": "오파 1.0 조향 우선 (예전 조향 보정 끄기)", "ready": True},
  # 넥스트 전용 (12/22): 1.0 모델이 커브에서 안쪽 선을 밟는 버릇 보완 (junpilot/inner_guard.py). '조향 우선'을 켜도 따로 동작
  "inner_guard": {"type": "bool", "default": False, "label": "커브 안쪽 선 지키기 (시험)", "ready": True},
  # 넥스트 전용 (12/25): PV5는 카메라가 높아 모델이 세상을 10%쯤 작게 봄 (junpilot/cam_height.py). 다음 시동부터 적용
  "cam_height_fix": {"type": "bool", "default": False, "label": "PV5 카메라 높이 맞추기 (시험)", "ready": True},
  "steer_stock": {"type": "bool", "default": True, "label": "예전 조향 보정 끄기 (커브 배율·미리 꺾기·차로 위치 보정)", "ready": True},
  # 차로 가운데 학습 (12/15): 직진·커브 상황별로 오파가 가운데에서 벗어나는 만큼 배워서 자동으로 되돌림
  "center_learn": {"type": "bool", "default": True, "label": "차로 가운데 학습 (직진·커브 모두 가운데로)", "ready": True},
  # 조향 튜닝: 커브에서 안쪽으로 붙으면 조향 양을 낮추거나 시점을 늦춤
  "curve_steer": {"type": "int", "default": 100, "min": 85, "max": 110,
                  "label": "커브 조향 양 (%) · 안쪽으로 붙으면 낮추기", "ready": True},
  "speed_cal": {"type": "int", "default": 103, "min": 95, "max": 110,
                "label": "표시 속도 보정 (%) · 계기판보다 낮으면 올리기", "ready": True},
  # 마지막에 쓴 차간거리 단계: 핸들 버튼으로 바꾸면 selfdrived가 저장한다. 설정 화면에는 보이지 않음 (hidden)
  # 12/17: '롱컨 시작 차간거리'와 같은 걸 고르는 칸처럼 보여서 화면에서는 하나로 합침
  "long_gap": {"type": "int", "default": 4, "min": 1, "max": 4, "label": "롱컨 차간거리 (마지막 단계)", "ready": True,
               "hidden": True},
  # 시동을 켤 때 롱컨 차간거리: '그대로 두기'는 순정처럼 마지막에 쓴 단계로 시작 (junpilot/long_gap.py)
  "long_gap_start": {"type": "choice", "default": 0, "choices": ["그대로 두기 (마지막 단계)", "1단", "2단", "3단", "4단"],
                     "label": "롱컨 차간거리 (시동 켤 때)", "ready": True},
  "long_accel": {"type": "choice", "default": 1, "choices": ["천천히", "보통", "빠름"],
                 "label": "롱컨 가속 반응 (앞차가 출발·멀어질 때)", "ready": True},
  "long_decel": {"type": "choice", "default": 0, "choices": ["일찍 부드럽게", "보통", "늦게"],
                 "label": "롱컨 감속 시작 (앞차에 다가갈 때)", "ready": True},
  "lead_slowdown": {"type": "choice", "default": 2, "choices": ["끔", "1.0초", "1.2초", "1.5초"],
                    "label": "앞차에 붙으면 미리 감속", "ready": True},
  "cutin_slowdown": {"type": "bool", "default": True, "label": "옆 차 끼어들기 감속", "ready": True},
  # 넥스트 전용 (12/27): 앞차 없이 빨간불·정지선에 설 때 모델이 끝에 감속을 풀고 기어가는 것 보완 (junpilot/stop_finish.py)
  "stop_finish": {"type": "bool", "default": True, "label": "롱컨: 정지선 앞에서 끝까지 서기", "ready": True},
  "cruise_learn": {"type": "bool", "default": True, "label": "커브·단속 자가 학습 (크루즈 중 손댄 것 기억)", "ready": True},
  "curve_learn": {"type": "bool", "default": True, "label": "커브 자가 학습", "ready": True},
  "close_lead_center": {"type": "bool", "default": True, "label": "앞차에 붙었을 때 차로 중앙 유지", "ready": True},
  "op_dm_alerts": {"type": "bool", "default": False, "label": "오파 운전자 모니터링 사용", "ready": True},
  "turn_yield_kph": {"type": "int", "default": 30, "min": 0, "max": 40,
                     "label": "방향등 켜고 회전할 때 핸들 넘기기 (km/h 이하)", "ready": True},
  # 넥스트 전용 (12/27): 운전자와 힘겨루기 줄이기 (opendbc carcontroller 빠른 양보)
  "quick_yield": {"type": "bool", "default": False, "label": "핸들 나눠 잡기: 미는 만큼만 비켜 주기 (시험)", "ready": True},
  # 2027-01-03: 순정 신호 한계(120도)를 넘겨 보는 시험. 25km/h 아래, 140도까지
  "big_turn_test": {"type": "bool", "default": False, "label": "핸들 120도 넘게 돌려 보기 (공터 시험용)", "ready": True},
  "steer_timing": {"type": "choice", "default": 2, "choices": ["더 일찍", "조금 일찍", "기본", "조금 늦게", "더 늦게"],
                   "label": "조향 시점 · 커브를 일찍 파고들면 늦게", "ready": True},
  # 차로 안 좌우 위치: 모델이 한쪽으로 붙어 가는 버릇을 천천히 되돌리고, 콤마4 장착 위치만큼 목표를 옮김
  "lane_center": {"type": "bool", "default": True, "label": "차로 가운데 맞추기 (한쪽으로 붙어 갈 때)", "ready": True},
  "lane_offset": {"type": "int", "default": 0, "min": -15, "max": 15,
                  "label": "차로 위치 보정 (cm) · 오른쪽으로 붙으면 +, 왼쪽으로 붙으면 −", "ready": True},
}

# 설정 화면 묶음(타일 메뉴): 이름은 setting_sections.py 에서 한 곳으로 관리
from openpilot.junpilot.setting_sections import section_of  # noqa: E402
for _k, _spec in JUNPILOT_SETTINGS.items():
  _spec["section"] = section_of(_k)

STEER_TIMING_OFFSET = [0.10, 0.05, 0.0, -0.05, -0.10]  # 초, 모델이 앞을 내다보는 시간에 더함


def steer_tuning() -> tuple[float, float]:
  """(커브 조향 배율, 조향 시점 보정 초). 설정을 못 읽으면 기본값."""
  try:
    s = get_settings()
    scale = min(max(int(s.get("curve_steer", 100)), 85), 110) / 100.0
    idx = int(s.get("steer_timing", 2))
    return scale, STEER_TIMING_OFFSET[idx] if 0 <= idx < len(STEER_TIMING_OFFSET) else 0.0
  except Exception:
    return 1.0, 0.0

_lock = threading.Lock()


def _path(name: str) -> str:
  return os.path.join(data_dir(), name)


def load(name: str, default):
  try:
    with open(_path(name)) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def save(name: str, value) -> None:
  with _lock:
    fd, tmp = tempfile.mkstemp(dir=data_dir())
    with os.fdopen(fd, "w") as f:
      json.dump(value, f, ensure_ascii=False, indent=2)
    os.replace(tmp, _path(name))


def get_settings() -> dict:
  saved = load("settings.json", {})
  if "lane_change_mode" not in saved and "auto_lane_change" in saved:  # 예전 설정(0=수동, 1~3=초) 옮기기
    saved["lane_change_mode"] = int(saved["auto_lane_change"]) + 1
  return {k: saved.get(k, spec["default"]) for k, spec in JUNPILOT_SETTINGS.items()}


def validate_setting(key: str, value):
  spec = JUNPILOT_SETTINGS.get(key)
  if spec is None:
    raise KeyError(key)
  t = spec["type"]
  if t == "bool":
    if not isinstance(value, bool):
      raise ValueError("켜기/끄기 값이어야 해요.")
  elif t in ("int", "choice"):
    if isinstance(value, bool) or not isinstance(value, int):
      raise ValueError("숫자여야 해요.")
    lo, hi = (0, len(spec["choices"]) - 1) if t == "choice" else (spec["min"], spec["max"])
    if not lo <= value <= hi:
      raise ValueError(f"{lo}~{hi} 사이 값이어야 해요.")
  return value


def set_settings(changes: dict) -> dict:
  current = get_settings()
  for k, v in changes.items():
    current[k] = validate_setting(k, v)
  save("settings.json", current)
  return current
