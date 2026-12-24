"""준파일럿 (넥스트, 시험): PV5 카메라 높이 맞추기.

PV5는 앞유리가 높아 콤마가 승용차보다 높이 달린다. 1.0 모델은 높이를 잘못 짐작해서 세상을 약 10% 작게 본다.
12/18~12/24 로그 확인 (GPS 속도와 차 속도는 거의 같음, 중앙값 1.00):
  - 카메라로 본 속도 / 실제 속도: 가운데값 0.91
  - 카메라로 본 앞차 거리 / 레이더 거리: 0.83~0.95
  - 차로 폭: 2.5~2.9m로 보임
모델에 넣는 그림에서 지평선 아래(위)를 SQUEEZE 배로 눌러 주면 바닥이 모델이 아는 높이에서 본 것처럼 된다.
12/23 영상 3개(3분)를 1.0 모델에 다시 넣어 본 결과 (실차 확인 아님):
  속도 비율 0.92·0.90·0.97 → 0.99·0.96·0.98, 앞차 거리 0.83~0.95 → 0.89~0.95, 차로 폭 2.55·2.86m → 2.77·3.15m
  직진 핸들은 그대로(0.2도 안), 커브에서는 3~12% 더 꺾으려 함 → 기본 꺼짐.
"""
import numpy as np

KEY = "cam_height_fix"
SQUEEZE = 0.905
HORIZON = {False: 47.6, True: 0.5 * (256 + 47.6)}   # 모델 입력에서 지평선 줄 (common/transformations/model.py)


def enabled(fingerprint: str, settings: dict | None = None) -> bool:
  """PV5에서 스위치를 켰을 때만. 설정을 못 읽으면 끔."""
  if str(fingerprint) != "KIA_PV5":
    return False
  try:
    if settings is None:
      from openpilot.junpilot.store import get_settings
      settings = get_settings()
    return bool(settings.get(KEY, False))
  except Exception:
    return False


def fix(warp: np.ndarray, bigmodel_frame: bool, on: bool) -> np.ndarray:
  """모델 좌표 → 카메라 좌표 행렬에 세로 눌림을 더한다. 꺼져 있으면 그대로."""
  if not on:
    return warp
  cy = HORIZON[bool(bigmodel_frame)]
  q = np.array([[1., 0., 0.], [0., 1. / SQUEEZE, cy * (1. - 1. / SQUEEZE)], [0., 0., 1.]])
  return (warp @ q).astype(warp.dtype)
