"""'오파 1.0 조향 우선' 스위치 (넥스트 전용, 12/17).
controlsd·modeld는 콤마 전용 부품 없이는 불러올 수 없어서, 실제 함수 코드를 문법 트리에서 꺼내 가짜 self로 돌린다."""
import ast
import math
import os
import types

from openpilot.junpilot import op_first, store

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _method(path, name, extra_globals):
  src = open(os.path.join(ROOT, path), encoding="utf-8").read()
  tree = ast.parse(src)
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
  mod = ast.Module(body=[fn], type_ignores=[])
  ns = {"math": math, "os": os, **extra_globals}
  exec(compile(mod, path, "exec"), ns)
  return ns[name]


def test_setting_defaults_off(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  assert store.get_settings()["op1_first"] is False
  assert op_first.enabled() is False
  store.set_settings({"op1_first": True})
  assert op_first.enabled() is True


def test_lat_smooth_kept_even_when_switch_on():
  """12/21 로그: 다듬기를 빼면 저속 회전에서 핸들 토크 떨림이 4~5배 → 스위치를 켜도 각도 조향 차는 다듬는다."""
  assert op_first.lat_smooth_seconds(True, 0.15, 0.0, on=False) == 0.15
  assert op_first.lat_smooth_seconds(True, 0.15, 0.0, on=True) == 0.15
  assert op_first.lat_smooth_seconds(False, 0.15, 0.0, on=True) == 0.0


def test_switch_forces_stock_steering(tmp_path, monkeypatch):
  """스위치를 켜면 '예전 조향 보정 끄기'를 꺼 둬도 순정 조향."""
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  f = _method("selfdrive/controls/controlsd.py", "jp_steer_stock", {})
  store.set_settings({"steer_stock": False, "op1_first": False})
  assert f(types.SimpleNamespace()) is False
  store.set_settings({"steer_stock": False, "op1_first": True})
  assert f(types.SimpleNamespace()) is True


class _LL:
  def __init__(self):
    self.calls = []
    self.dirty = False

  def update(self, dt, v, active, enabled, *a, **k):
    self.calls.append(enabled)
    return 0.001 if enabled else 0.0

  def reset_bins(self):
    pass


def test_switch_does_not_turn_off_center_learn(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  f = _method("selfdrive/controls/controlsd.py", "jp_lane_learn",
              {"DT_CTRL": 0.01, "LaneChangeState": types.SimpleNamespace(off=0)})
  lane = types.SimpleNamespace(x=[0.0, 10.0], y=[-1.7, -1.7])
  lane_r = types.SimpleNamespace(x=[0.0, 10.0], y=[1.7, 1.7])
  model = types.SimpleNamespace(laneLines=[lane, lane, lane_r, lane_r], laneLineProbs=[0.9, 0.9, 0.9, 0.9],
                                meta=types.SimpleNamespace(laneChangeState=0))
  cs = types.SimpleNamespace(vEgo=20.0, leftBlinker=False, rightBlinker=False, steeringPressed=False)
  # 12/25: 같이 꺼지는 바람에 가운데 학습이 안 돌고 있었음. 이제 자기 스위치로만 꺼짐
  for learn, on, expect in ((True, False, 0.001), (True, True, 0.001), (False, True, 0.0)):
    store.set_settings({"center_learn": learn, "op1_first": on})
    ll = _LL()
    self = types.SimpleNamespace(_jp_ll=ll, _jp_ll_save=0,
                                 jp_lines=lambda cs, m: ([-1.7, -1.7], [1.7, 1.7], 0.9, 0.9, False))
    assert f(self, cs, model, 0.0, True) == expect
    assert ll.calls[-1] is learn


def test_both_smoothing_sites_use_switch():
  """modeld와 controlsd가 같은 함수로 다듬기 시간을 정해야 모델 지연 보정이 어긋나지 않는다."""
  for path in ("selfdrive/modeld/modeld.py", "selfdrive/controls/controlsd.py"):
    src = open(os.path.join(ROOT, path), encoding="utf-8").read()
    assert "lat_smooth_seconds(" in src and "op_first" in src, path
