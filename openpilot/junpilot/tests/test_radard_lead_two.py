"""두 번째 앞차가 첫 번째 앞차와 같은 레이더 물체로 중복되지 않는지 (2026-12 주행 로그에서 항상 같은 값으로 나오던 문제)."""
from types import SimpleNamespace

from openpilot.selfdrive.controls.radard import KalmanParams, Track, get_lead
from openpilot.common.realtime import DT_MDL


def _track(tid, d, y, v_rel, v_ego):
  t = Track(tid, v_rel + v_ego, KalmanParams(DT_MDL))
  t.update(d, y, v_rel, v_rel + v_ego)
  return t


def _vision(x, y, v, prob=0.9):
  # 카메라 기준 거리(x) = 레이더 거리 + RADAR_TO_CAMERA(1.52m)
  return SimpleNamespace(x=[x + 1.52], xStd=[2.0], y=[-y], yStd=[1.0], v=[v], vStd=[1.0], a=[0.0], prob=prob)


def test_lead_two_not_duplicated():
  v_ego = 15.0
  tracks = {1: _track(1, 30.0, 0.0, -1.0, v_ego)}
  one = get_lead(v_ego, True, tracks, _vision(30.0, 0.0, 14.0), v_ego, 0.9)
  assert one["present"] and one["radarTrackId"] == 1
  # 두 번째 앞차 카메라 추정이 엉뚱해도 같은 레이더 물체(1번)를 다시 쓰지 않음
  two = get_lead(v_ego, True, tracks, _vision(34.0, 0.0, 14.0), v_ego, 0.9, low_speed_override=False,
                 exclude_track_id=one["radarTrackId"])
  assert two.get("radarTrackId", -1) != 1


def test_lead_two_uses_other_track():
  v_ego = 15.0
  tracks = {1: _track(1, 30.0, 0.0, -1.0, v_ego), 2: _track(2, 55.0, 0.2, 0.0, v_ego)}
  two = get_lead(v_ego, True, tracks, _vision(55.0, 0.2, 15.0), v_ego, 0.9, low_speed_override=False, exclude_track_id=1)
  assert two["present"] and two["radarTrackId"] == 2
