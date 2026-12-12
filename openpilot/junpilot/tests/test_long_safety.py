from datetime import datetime, UTC

from openpilot.junpilot import long_safety as ls


def test_lead_tau_only_when_braking():
  assert ls.lead_accel_tau(-2.0, 1.5) == ls.LEAD_BRAKE_TAU
  assert ls.lead_accel_tau(-0.5, 1.5) == 1.5
  assert ls.lead_accel_tau(1.0, 1.5) == 1.5
  # 이미 작은 값이면 그대로
  assert ls.lead_accel_tau(-2.0, 0.1) == 0.1


def test_early_decel_only_near():
  # 어젯밤 주행처럼 충돌까지 17초 남은 먼 접근에서는 미리 줄이지 않음
  assert ls.early_decel_factor(0, 68.0, 4.0) == 0.0
  # 충돌까지 4초면 최대로 적용
  assert ls.early_decel_factor(0, 16.0, 4.0) == 1.0
  # 중간은 서서히
  f = ls.early_decel_factor(0, 28.0, 4.0)  # 7초
  assert 0.4 < f < 0.6
  # '늦게'(2)와 다가가지 않을 때는 0
  assert ls.early_decel_factor(2, 10.0, 4.0) == 0.0
  assert ls.early_decel_factor(0, 10.0, 0.0) == 0.0
  # '보통'은 더 늦게 시작
  assert ls.early_decel_factor(1, 32.0, 4.0) == 0.0
  assert ls.early_decel_factor(0, 32.0, 4.0) > 0.0


def test_night_by_kst_season():
  # 12월 서울: 오후 6시 반(KST)은 밤, 낮 12시는 낮
  assert ls.is_night(datetime(2026, 12, 10, 9, 30, tzinfo=UTC))
  assert not ls.is_night(datetime(2026, 12, 10, 3, 0, tzinfo=UTC))
  # 6월 서울: 오후 7시(KST)는 아직 낮, 밤 9시는 밤
  assert not ls.is_night(datetime(2026, 6, 20, 10, 0, tzinfo=UTC))
  assert ls.is_night(datetime(2026, 6, 20, 12, 0, tzinfo=UTC))
  # 시계가 안 맞으면(부팅 직후 1970년 등) 밤으로 보지 않음
  assert not ls.is_night(datetime(1970, 1, 1, 15, 0, tzinfo=UTC))


def test_night_min_gap():
  v = 50 / 3.6
  assert ls.night_t_follow(0.6, v, True) == 1.0
  assert ls.night_t_follow(1.45, v, True) == 1.45
  assert ls.night_t_follow(0.6, v, False) == 0.6
  assert ls.night_t_follow(0.6, 20 / 3.6, True) == 0.6  # 저속 정체는 그대로


def test_accel_cap_toward_lead():
  v = 13.8  # 약 50km/h
  # 어젯밤 63분 구간: 21m, 앞차와 비슷한 속도, 0.6+0.8초 간격 → 더 가속하지 않음
  assert ls.cap_accel_toward_lead(0.8, v, True, 21.0, 13.8, 1.0) == ls.ACCEL_CAP_TOWARD_LEAD
  # 앞차가 확실히 더 빠르면 그대로
  assert ls.cap_accel_toward_lead(0.8, v, True, 21.0, 15.0, 1.0) == 0.8
  # 멀리 있으면 그대로
  assert ls.cap_accel_toward_lead(0.8, v, True, 60.0, 13.8, 1.0) == 0.8
  # 감속은 건드리지 않음, 앞차 없으면 그대로
  assert ls.cap_accel_toward_lead(-2.0, v, True, 10.0, 5.0, 1.0) == -2.0
  assert ls.cap_accel_toward_lead(0.8, v, False, 0.0, 0.0, 1.0) == 0.8


def _run_loss(seq, dt=0.05):
  from openpilot.junpilot.long_safety import LeadLossHold
  h = LeadLossHold()
  return [h.update(dt, d is not None, d if d is not None else 0.0) for d in seq]


def test_close_lead_lost_holds_accel_then_releases():
  # 12/12 08:58: 앞차 22m → 레이더가 놓쳐 80m 먼 차로 바뀜
  out = _run_loss([22.0] * 10 + [80.0] * 120)
  assert out[9] is None
  assert out[10] == 0.0 and out[10 + 29] == 0.0      # 1.5초 동안 가속 0
  assert 0.0 < out[10 + 45] < 1.0                      # 그다음 천천히 풀림
  assert out[-1] is None                                # 결국 제한 없음


def test_far_lead_lost_or_gradual_change_does_nothing():
  assert all(c is None for c in _run_loss([60.0] * 10 + [None] * 40))      # 먼 앞차가 사라짐
  assert all(c is None for c in _run_loss([20.0 + 0.3 * i for i in range(60)]))  # 서서히 멀어짐


def test_stepwise_loss_at_20hz_is_caught():
  # 실제 rlog처럼 0.05초마다 조금씩 멀어지며 놓침
  out = _run_loss([22.0] * 10 + [24.4, 37.9, 50.4, 52.3, 79.1] + [80.0] * 60)
  assert 0.0 in out[10:16]


def test_new_close_lead_cancels_hold():
  out = _run_loss([20.0] * 5 + [None] * 5 + [18.0] * 10)
  assert out[5] == 0.0 and out[-1] is None
