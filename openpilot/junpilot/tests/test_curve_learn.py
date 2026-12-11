from openpilot.junpilot import curve_learn as cl


def _drive(lr, t, secs, v, model, actual, pressed, blinker=False):
  out = None
  for _ in range(int(secs / 0.01)):
    k = lr.update(t, v, model, actual, True, pressed, blinker)
    out = out or k
    t += 0.01
  return t, out


def test_learns_less_steer_after_corrections(tmp_path):
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t = 0.0
  assert lr.scale(0.01, 10) == 1.0
  for _ in range(cl.FULL_COUNT * 3):  # 왼쪽 급한 커브에서 매번 10% 덜 꺾도록 고쳐 줌
    t, key = _drive(lr, t, 1.0, 10, 0.01, 0.009, True)
    t, _ = _drive(lr, t, 0.5, 10, 0.01, 0.01, False)
  s = lr.scale(0.01, 10)
  assert 0.88 < s < 0.95
  assert lr.scale(-0.01, 10) == 1.0          # 반대 방향 커브는 따로
  assert lr.scale(0.01, 20) == 1.0           # 다른 속도대(50km/h 이상)도 따로
  lr.save()
  assert abs(cl.CurveLearner(lr.path).scale(0.01, 10) - s) < 1e-9  # 저장됨


def test_ignores_short_taps_lane_changes_and_straights(tmp_path):
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t, _ = _drive(lr, 0.0, 0.2, 15, 0.01, 0.005, True)       # 잠깐 툭
  t, _ = _drive(lr, t, 0.5, 15, 0.01, 0.01, False)
  t, _ = _drive(lr, t, 1.0, 15, 0.01, 0.005, True, True)   # 깜빡이 (차선 변경)
  t, _ = _drive(lr, t, 0.5, 15, 0.01, 0.01, False)
  t, _ = _drive(lr, t, 1.0, 15, 0.0005, 0.0002, True)      # 직선
  t, _ = _drive(lr, t, 0.5, 15, 0.01, 0.01, False)
  assert lr.bins == {}


def test_scale_is_bounded(tmp_path):
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t = 0.0
  for _ in range(30):
    t, _ = _drive(lr, t, 1.0, 15, 0.01, 0.001, True)   # 말도 안 되게 덜 꺾음
    t, _ = _drive(lr, t, 0.5, 15, 0.01, 0.01, False)
  assert lr.scale(0.01, 15) == cl.SCALE_CLIP[0]
  assert cl.describe(lr.bins)[0]["percent"] == 80


def test_fine_tune_status(tmp_path):
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t = 0.0
  k = cl.KNOTS[2]  # 마디에 딱 맞는 굽기·저속이면 비중 1로 한 마디만 배움
  for _ in range(cl.FULL_COUNT):
    t, _ = _drive(lr, t, 1.0, 10, k, k * 0.9, True)
    t, _ = _drive(lr, t, 0.5, 10, 0.0, 0.0, False)
  key = cl.bucket(k, 10)
  assert cl.status(lr.bins[key]).startswith("완전 적용")
  t, _ = _drive(lr, t, 1.0, 10, k, k * 0.9, True)   # 완전 적용 뒤 또 고침
  t, _ = _drive(lr, t, 0.5, 10, 0.0, 0.0, False)
  assert lr.bins[key]["fine"] == 1 and cl.status(lr.bins[key]).startswith("1회 세밀 보정 중")
  for _ in range(cl.STABLE_PASSES):                   # 고치지 않고 3초씩 지나감
    t, _ = _drive(lr, t, 3.0, 10, k, k, False)
    t, _ = _drive(lr, t, 0.5, 10, 0.0, 0.0, False)
  assert cl.status(lr.bins[key]).startswith("안정")
  assert cl.describe(lr.bins)[0]["fine"] == 1


def test_learning_spreads_to_similar_curves(tmp_path):
  """한 굽기에서 배운 게 조금 다른 굽기·속도에도 (덜) 적용된다 — 1세대는 칸이 다르면 효과 0."""
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t = 0.0
  for _ in range(4):
    t, _ = _drive(lr, t, 1.0, 10, 0.012, 0.0102, True)   # 15% 덜 꺾도록
    t, _ = _drive(lr, t, 0.5, 10, 0.0, 0.0, False)
  here = lr.scale(0.012, 10)
  near = lr.scale(0.009, 12.5)    # 조금 완만하고 조금 빠른 커브
  assert here < 0.94
  assert here <= near < 0.99
  assert lr.scale(0.002, 10) == 1.0   # 아주 완만한 커브는 거의 안 건드림


def test_unwinding_on_curve_exit_is_learned(tmp_path):
  """커브를 빠져나오며 운전자가 핸들을 반대로 풀면(부호 반대) 버리지 않고 '덜 꺾어라'로 배운다."""
  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  t = 0.0
  for _ in range(4):
    t, _ = _drive(lr, t, 1.0, 8, 0.03, -0.002, True)
    t, key = _drive(lr, t, 0.5, 8, 0.0, 0.0, False)   # 손을 떼는 순간 표본 확정
  assert key is not None
  assert lr.scale(0.03, 8) < 0.85


def test_learns_to_lead_when_driver_turns_early(tmp_path):
  """운전자가 모델보다 0.2초 앞서 핸들을 돌리면 타이밍을 배운다. 같은 타이밍이면 0으로 남는다."""
  def ramp(tt):
    return 0.004 + 0.02 * min(max(tt, 0.0), 1.5) / 1.5   # 커브 진입: 곡률이 점점 커짐

  lr = cl.CurveLearner(str(tmp_path / "l.json"))
  same = cl.CurveLearner(str(tmp_path / "s.json"))
  t = 0.0
  for _ in range(5):
    t0 = t
    for i in range(150):
      tt = i * 0.01
      lr.update(t, 12, ramp(tt), ramp(tt + 0.2), True, True, False)
      same.update(t, 12, ramp(tt), ramp(tt), True, True, False)
      t += 0.01
    for _ in range(50):
      lr.update(t, 12, 0.0, 0.0, True, False, False)
      same.update(t, 12, 0.0, 0.0, True, False, False)
      t += 0.01
    assert t > t0
  assert 0.15 <= lr.lead_seconds() <= cl.LEAD_MAX
  assert same.lead_seconds() == 0.0
  lr.save()
  assert abs(cl.CurveLearner(lr.path).lead_seconds() - lr.lead_seconds()) < 1e-9


def test_old_format_file_still_loads(tmp_path):
  import json
  p = tmp_path / "l.json"
  p.write_text(json.dumps({"L2s0": {"ratio": 0.9, "n": 5}}))
  lr = cl.CurveLearner(str(p))
  assert lr.scale(cl.KNOTS[2], 10) == 0.9
  assert lr.lead_seconds() == 0.0


def test_curvature_ahead():
  t = [0.0, 0.5, 1.0]
  assert abs(cl.curvature_ahead([10, 10, 10], [0.0, 0.1, 0.2], t, 0.5) - 0.01) < 1e-9
  assert cl.curvature_ahead([], [], [], 0.2) == 0.0
