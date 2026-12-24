"""'오파 1.0 우선' 스위치 (넥스트 전용, 12/17).

켜면 1.0 주행 모델과 겹치는 준파일럿 조향 보정을 끈다:
  - 예전 조향 보정(커브 배율·미리 꺾기·차로 가운데 맞추기)
그대로 두는 것: 차로 가운데 학습(12/25: 같이 꺼져서 왼쪽 치우침이 안 고쳐지고 있었음), 앞차 근접 시 차로 중앙 유지(12/24), 커브 안쪽 선 지키기, 각도 조향 차 곡률 0.15초 다듬기
  (12/21 로그: 빼면 저속 회전에서 목표각 계단 5배, 핸들 토크 떨림 4~5배. 1.0 순정은 0초지만 PV5에는 필요),
  차간거리 1~4단, 롱컨 안전 보정(가속 제한·앞차 사라짐 대기), 순정 카메라 긴급제동 우선,
정차 후 출발, 단속카메라 감속, 차선이탈 경고, PV5 차량 지원·판다 안전 코드.
커브·앞차·끼어들기 감속은 넥스트(1.0 롱컨)에서 이미 주행 모델에 맡기고 있어서 이 스위치와 상관없다.
"""

KEY = "op1_first"


def enabled(settings: dict | None = None) -> bool:
  """설정을 못 읽으면 끈 것으로 본다(지금까지와 같은 동작)."""
  try:
    if settings is None:
      from openpilot.junpilot.store import get_settings
      settings = get_settings()
    return bool(settings.get(KEY, False))
  except Exception:
    return False


def lat_smooth_seconds(is_angle: bool, angle_s: float, base_s: float, on: bool) -> float:
  """조향 곡률 다듬는 시간. 스위치와 상관없이 각도 조향 차는 다듬는다 (12/21: 빼면 저속에서 핸들이 떨림).
  on 인자는 호출하는 쪽(modeld·controlsd)과 맞추려고 남겨 둠."""
  return angle_s if is_angle else base_s
