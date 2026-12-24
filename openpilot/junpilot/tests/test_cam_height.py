"""PV5 카메라 높이 맞추기: 좌표 계산만 확인 (실차 검증 아님)."""
import numpy as np

from openpilot.common.transformations.model import get_warp_matrix, medmodel_intrinsics, sbigmodel_intrinsics
from openpilot.junpilot import cam_height, live_settings, store

K = np.array([[1141.5, 0, 672], [0, 1141.5, 380], [0, 0, 1.]])


def test_off_by_default_and_pv5_only(monkeypatch, tmp_path):
  assert store.JUNPILOT_SETTINGS["cam_height_fix"]["default"] is False
  assert cam_height.enabled("KIA_PV5", {"cam_height_fix": True})
  assert not cam_height.enabled("KIA_PV5", {})
  assert not cam_height.enabled("KIA_EV6", {"cam_height_fix": True})
  assert not live_settings.allowed("cam_height_fix", "drive") and not live_settings.allowed("cam_height_fix", "stop")


def test_off_returns_same_matrix():
  w = get_warp_matrix(np.zeros(3), K, False).astype(np.float32)
  assert cam_height.fix(w, False, False) is w


def test_ground_looks_like_lower_camera():
  """높이 h/SQUEEZE에서 본 바닥 점이, 모델 그림에서는 높이 h에서 본 자리에 온다. 거리·좌우는 그대로."""
  h = 1.33
  for big, mk in ((False, medmodel_intrinsics), (True, sbigmodel_intrinsics)):
    w = get_warp_matrix(np.zeros(3), K, big).astype(np.float32)
    f = cam_height.fix(w, big, True)
    assert f.dtype == np.float32
    for z, x in ((10., -1.6), (20., 1.6), (50., 0.)):
      real = K @ np.array([x, h / cam_height.SQUEEZE, z])
      want = mk @ np.array([x, h, z])
      got = np.linalg.solve(f.astype(float), real)
      np.testing.assert_allclose(got[:2] / got[2], want[:2] / want[2], atol=0.05)
