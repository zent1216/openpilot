"""PV5 롱컨 차간거리 시작 단계 유지 + 카메라 단계 맞추기.

LongGap(selfdrived)과 JunpilotGapSetter(carcontroller)를 함께 돌리고, 카메라는 '차간거리 버튼 한 번에 한 단계 내림
(1 다음은 4)'으로 흉내 낸다. 실제 카메라가 이렇게 반응하는지는 12/15 로그(운전자 누름 2→1→4→3→2→1)로 본 것이다.
"""
from opendbc.car.hyundai.junpilot_buttons import JunpilotGapSetter, GAP_INTERVAL, GAP_MAX_PRESSES
from openpilot.junpilot import long_gap
from openpilot.junpilot.long_gap import LongGap, SYNC_GIVE_UP, start_gap, step_down

DT = 0.01


class Car:
  """selfdrived(LongGap) + carcontroller(GapSetter) + 카메라를 한 주기씩 돌린다.

  실차 순서를 흉내 냄: 운전자가 버튼을 누르고 있는 동안(HOLD초) carcontroller는 '누르는 중'을 보고, 카메라는 누르는
  순간 한 단계 내리고, selfdrived는 손을 뗄 때 누름을 받는다. 오파 단계가 carcontroller까지 가는 데 DELAY주기 걸린다.
  """
  HOLD = 0.2
  DELAY = 2

  def __init__(self, saved_gap, cam_gap, cam_works=True):
    self.lg = LongGap(saved_gap)
    self.setter = JunpilotGapSetter()
    self.cam = cam_gap        # 0 = 크루즈 메인 꺼짐(카메라 단계 안 보임)
    self.cam_works = cam_works
    self.presses = 0          # 우리가 보낸 버튼 수
    self.saves = []
    self.alerts = 0
    self.want_q = [self.lg.gap] * self.DELAY
    self.hold = 0

  def step(self, enabled=True):
    released = False
    if self.hold:
      self.hold -= 1
      released = self.hold == 0
    save, alert = self.lg.update(DT, self.cam, released, enabled)
    if save:
      self.saves.append(self.lg.gap)
    self.alerts += int(alert)
    self.want_q.append(self.lg.gap)
    want = self.want_q.pop(0)
    if self.setter.update(want, self.cam, enabled, self.hold > 0 or released, op_long=True):
      self.presses += 1
      if self.cam_works and self.cam:
        self.cam = step_down(self.cam)

  def press(self, enabled=True):
    """운전자가 차간거리 버튼을 한 번 누르고 뗀다."""
    if self.cam:
      self.cam = step_down(self.cam)
    self.hold = int(round(self.HOLD / DT))
    for _ in range(self.hold):
      self.step(enabled)

  def run(self, seconds, **kw):
    for _ in range(int(round(seconds / DT))):
      self.step(**kw)


def test_start_gap_setting():
  assert start_gap({"long_gap_start": 0, "long_gap": 2}) == 2   # 그대로 두기 → 마지막 단계
  assert start_gap({"long_gap_start": 3, "long_gap": 2}) == 3   # 정한 단계
  assert start_gap({"long_gap": 1}) == 1                         # 새 설정이 없던 예전 설정 파일
  assert start_gap({"long_gap_start": 0, "long_gap": 9}) == 4   # 이상한 값이면 4단
  assert start_gap({}) == 4


def test_log_case_saved4_camera1_keeps_4_and_syncs_camera():
  # 12/15 20:34 로그: 저장 4단, 크루즈 켜자 카메라 1단 → 예전엔 1단으로 바뀌었음
  car = Car(saved_gap=4, cam_gap=0)
  car.run(5.0, enabled=False)
  car.cam = 1                                 # 크루즈 메인 켜짐, 카메라 단계 보임
  car.run(1.0, enabled=False)
  assert car.lg.gap == 4 and car.presses == 0   # 오파가 꺼져 있으면 누르지 않음, 단계는 그대로
  car.run(5.0, enabled=True)
  assert car.lg.gap == 4 and car.cam == 4       # 1→4 한 번 눌러 맞춤
  assert car.presses == 1
  assert car.saves == [] and car.alerts == 0    # 저장·알림 없음
  assert not car.lg.syncing
  car.run(30.0, enabled=True)
  assert car.presses == 1                       # 맞춘 뒤로는 더 안 누름


def test_sync_needs_several_presses():
  car = Car(saved_gap=2, cam_gap=4)            # 4→3→2 두 번
  car.run(10.0)
  assert (car.lg.gap, car.cam, car.presses) == (2, 2, 2)
  assert car.saves == []


def test_driver_press_after_sync_follows_camera_and_saves():
  car = Car(saved_gap=3, cam_gap=3)
  car.run(2.0)
  assert car.presses == 0
  car.press()                  # 3 → 2
  car.run(1.0)
  assert (car.lg.gap, car.cam) == (2, 2)
  assert car.saves == [2] and car.alerts == 1
  assert car.presses == 0                      # 운전자가 고른 걸 되돌리지 않음
  car.press()                  # 2 → 1
  car.press()                  # 1 → 4
  car.run(3.0)
  assert (car.lg.gap, car.cam, car.presses) == (4, 4, 0)
  assert car.saves == [2, 1, 4]


def test_driver_press_while_syncing_steps_our_gap_and_camera_follows():
  car = Car(saved_gap=2, cam_gap=4)
  car.run(0.5)                                 # 크루즈 켠 직후 1초는 버튼을 안 누름 → 아직 맞추는 중
  assert car.lg.syncing and car.presses == 0
  car.press()                  # 운전자 누름: 우리 2 → 1, 카메라 4 → 3
  assert car.lg.gap == 1 and car.saves == [1] and car.alerts == 1
  car.run(10.0)
  assert (car.lg.gap, car.cam) == (1, 1)       # 카메라를 1로 맞춤 (3→2→1)
  assert not car.lg.syncing


def test_camera_ignores_buttons_gives_up_after_timeout():
  car = Car(saved_gap=4, cam_gap=2, cam_works=False)
  car.run(SYNC_GIVE_UP - 1.0)
  assert car.lg.gap == 4 and car.lg.syncing
  assert car.presses == GAP_MAX_PRESSES         # 한 번 켤 때 최대 누름 수를 넘지 않음
  car.run(2.0)
  assert car.lg.gap == 2 and not car.lg.syncing # 예전처럼 카메라 단계를 따름
  assert car.saves == [2] and car.alerts == 0
  car.run(30.0)
  assert car.presses == GAP_MAX_PRESSES


def test_give_up_timer_counts_only_while_enabled():
  car = Car(saved_gap=4, cam_gap=2, cam_works=False)
  car.run(SYNC_GIVE_UP * 3, enabled=False)
  assert car.lg.gap == 4 and car.lg.syncing and car.presses == 0


def test_camera_off_and_on_again_resyncs():
  car = Car(saved_gap=3, cam_gap=3)
  car.run(2.0)
  car.cam = 0                                  # 크루즈 메인 끔
  car.run(1.0, enabled=False)
  assert car.lg.gap == 3
  car.cam = 1                                  # 다시 켰더니 카메라가 1단
  car.run(5.0)
  assert (car.lg.gap, car.cam) == (3, 3)
  assert car.saves == []


def test_driver_press_while_camera_unknown_steps_down():
  car = Car(saved_gap=1, cam_gap=0)
  car.press()
  assert car.lg.gap == 4 and car.saves == [4] and car.alerts == 1


def test_admin_page_change_resyncs_camera():
  car = Car(saved_gap=3, cam_gap=3)
  car.run(2.0)
  car.lg.set_gap(1)                            # 관리 페이지에서 1단으로
  assert car.lg.syncing
  car.run(5.0)
  assert (car.lg.gap, car.cam) == (1, 1)
  assert car.saves == []                       # 관리 페이지가 이미 저장함


def test_press_interval_respected():
  car = Car(saved_gap=1, cam_gap=4)            # 4→3→2→1 세 번
  times = []
  for i in range(int(10 / DT)):
    before = car.presses
    car.step()
    if car.presses != before:
      times.append(i * DT)
  assert len(times) == 3
  assert all(b - a >= GAP_INTERVAL - 1e-6 for a, b in zip(times, times[1:], strict=False))
  assert times[0] >= 1.0 - 1e-6                 # 켠 직후 1초는 기다림


def test_module_has_no_side_effects_on_import():
  assert long_gap.SYNC_GIVE_UP > GAP_MAX_PRESSES * GAP_INTERVAL + 1.0


def test_driver_press_and_new_gap_in_same_cycle_still_syncs():
  # 오파 단계가 carcontroller에 바로 닿아서 '운전자 누름'과 '원하는 단계 바뀜'이 같은 주기에 오는 경우에도 멈추면 안 됨
  class FastCar(Car):
    DELAY = 0
  car = FastCar(saved_gap=2, cam_gap=4)
  car.run(0.5)
  car.press()
  car.run(10.0)
  assert (car.lg.gap, car.cam) == (1, 1)
