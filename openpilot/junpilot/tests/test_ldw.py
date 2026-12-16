"""차선 이탈 경고 (selfdrive/controls/lib/ldw.py) 준파일럿 변경 검사."""
import json
import os
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib import ldw as L

DT = L.DT_MDL


def _md(ly, ry, lp=0.95, rp=0.95, dl=0.0, dr=0.0):
  dp = [0.0] * 8
  dp[3], dp[4] = dl, dr  # laneChangeLeft, laneChangeRight
  return NS(meta=NS(desirePrediction=dp), laneLineProbs=[0.0, lp, rp, 0.0], laneLines=[None, NS(y=[ly]), NS(y=[ry]), None])


def _run(frames, v=17.0):
  """frames: (ly, ry, lp, rp, dl, dr) 목록. 왼쪽 경고가 처음 켜진 프레임 번호와 켜진 프레임 수."""
  w = L.LaneDepartureWarning()
  w.last_blinker_frame = -10000
  first, n = None, 0
  for i, f in enumerate(frames):
    w.update(i, _md(*f), NS(vEgo=v, leftBlinker=False, rightBlinker=False), NS(latActive=False))
    if w.left:
      n += 1
      if first is None:
        first = i
  return first, n


def _drift(width, speed_mps, start_off=0.0, secs=4.0):
  """차가 왼쪽으로 speed_mps 로 밀려 감. 차선이 가까워질수록 모델의 차선 변경 확률도 오름."""
  out = []
  for i in range(int(secs / DT)):
    off = start_off + speed_mps * i * DT    # 왼쪽으로 벗어난 양
    ly, ry = -width / 2 + off, width / 2 + off
    dl = min(0.05 + max(0.0, ly + 1.2) * 2.0, 0.9)
    out.append((ly, ry, 0.95, 0.95, dl, 0.0))
  return out


def _first_line_close(frames):
  return next(i for i, f in enumerate(frames) if f[0] > -(1.08 + L.CAMERA_OFFSET) and f[4] > L.LANE_DEPARTURE_THRESHOLD)


def test_real_rain_log_false_alarms_reduced():
  d = json.load(open(os.path.join(os.path.dirname(__file__), "fixtures", "ldw_rain_1216.json")))
  w = L.LaneDepartureWarning()
  alerts, last, on = 0, -999, False
  for i, (_, v, lb, rb, lat, lp, rp, ly, ry, dl, dr) in enumerate(d["rows"]):
    w.update(i, _md(ly, ry, lp, rp, dl, dr), NS(vEgo=v, leftBlinker=lb, rightBlinker=rb), NS(latActive=lat))
    if w.warning and not on and i - last > 60:  # 경고는 한 번 울리면 3초
      alerts, last = alerts + 1, i
    on = w.warning
  assert alerts <= 3, alerts   # 예전 코드 9번


def test_narrow_lane_real_drift_still_warns_within_hold():
  for speed in (0.2, 0.5, 1.0):   # 천천히 ~ 빠르게 (초속 m)
    fr = _drift(2.6, speed)
    first, n = _run(fr)
    assert first is not None, speed
    delay = (first - _first_line_close(fr)) * DT
    assert delay <= L.NARROW_HOLD + 0.06, (speed, delay)


def test_wide_lane_no_extra_delay():
  fr = _drift(3.6, 0.5, start_off=0.3)
  first, _ = _run(fr)
  assert first == _first_line_close(fr)


def test_jumpy_line_does_not_warn():
  # 반사로 왼쪽 차선이 프레임마다 -1.3 과 -1.0 사이를 오감 (확률은 높음). 넓은 차로라 기다림 없이도 막혀야 함
  fr = [((-1.0 if i % 2 else -1.3), 2.4, 0.9, 0.9, 0.3, 0.0) for i in range(80)]
  first, _ = _run(fr)
  assert first is None


def test_steady_close_line_in_narrow_lane_warns_after_hold():
  fr = [(-1.0, 1.6, 0.9, 0.9, 0.3, 0.0)] * 40
  first, n = _run(fr)
  assert first is not None and abs(first * DT - L.NARROW_HOLD) < 0.06, first
  assert n >= 25


def test_lane_not_visible_or_lat_active_no_warning():
  fr = [(-1.0, 1.6, 0.4, 0.9, 0.5, 0.0)] * 40
  assert _run(fr)[0] is None
  w = L.LaneDepartureWarning()
  w.last_blinker_frame = -10000
  for i in range(40):
    w.update(i, _md(-1.0, 1.6, dl=0.5), NS(vEgo=17.0, leftBlinker=False, rightBlinker=False), NS(latActive=True))
    assert not w.left
