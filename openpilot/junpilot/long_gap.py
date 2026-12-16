"""준파일럿 (PV5 롱컨): 차간거리 단계(1~4)를 시동 사이에도 이어 가고, 카메라(순정) 단계를 거기에 맞춘다.

예전엔 카메라 단계가 처음 보이는 순간 그 값을 그대로 따라가서, 시동을 켤 때마다 카메라 자기 값(1·2단 등)으로
바뀌었다 (12/15 로그: 저장 4단 → 카메라 1단으로 바뀜). 이제는:
  - 시작 단계: 설정 '롱컨 시작 차간거리'가 1~4단이면 그 단계, '그대로 두기'면 마지막에 쓴 단계
  - 카메라 단계가 처음 보이면(또는 크루즈 메인을 다시 켜면) 따라가지 않고 '맞추는 중'이 된다.
    carcontroller가 차간거리 버튼을 대신 눌러 카메라를 우리 단계로 맞춘다. 그동안 카메라 값이 바뀌어도 무시
  - 맞추는 중에 운전자가 버튼을 누르면 순정처럼 한 단계 내림 (4→3→2→1→4), 카메라는 다시 그 단계로 맞춤
  - 맞춰진 뒤로는 예전처럼 카메라를 따라감 (운전자가 버튼으로 바꾼 단계 = 계기판 단계)
  - 오파가 켜진 채로 SYNC_GIVE_UP초가 지나도 못 맞추면 예전처럼 카메라 단계를 따름 (버튼이 안 먹는 경우 대비)
"""

SYNC_GIVE_UP = 20.0  # 초 (오파가 켜져 있고 카메라 단계가 보이는 시간만 셈)


def step_down(gap: int) -> int:
  return 4 if gap <= 1 else gap - 1


def start_gap(settings: dict) -> int:
  start = int(settings.get("long_gap_start", 0) or 0)
  if 1 <= start <= 4:
    return start
  saved = int(settings.get("long_gap", 4) or 4)
  return saved if 1 <= saved <= 4 else 4


class LongGap:
  def __init__(self, gap: int):
    self.gap = gap if 1 <= gap <= 4 else 4
    self.syncing = False
    self.cam_prev = 0
    self.sync_t = 0.0

  def set_gap(self, gap: int):
    """관리 페이지에서 단계를 바꿨을 때: 그 단계로 두고 카메라를 다시 맞춤."""
    if 1 <= gap <= 4 and gap != self.gap:
      self.gap = gap
      self.syncing = self.cam_prev != 0 and self.cam_prev != gap
      self.sync_t = 0.0

  def update(self, dt: float, cam_gap: int, driver_pressed: bool, enabled: bool) -> tuple[bool, bool]:
    """매 주기 호출. (바뀌었으니 저장할지, 운전자가 바꿔서 알림을 띄울지)를 돌려준다."""
    cam = cam_gap if 1 <= cam_gap <= 4 else 0
    prev = self.cam_prev
    self.cam_prev = cam
    old = self.gap

    if cam and not prev:  # 카메라 단계가 새로 보임 → 따라가지 않고 우리 단계로 맞춤
      self.syncing = cam != self.gap
      self.sync_t = 0.0

    if not cam:
      self.syncing = False
      if driver_pressed:
        self.gap = step_down(self.gap)
    elif self.syncing:
      if driver_pressed:
        self.gap = step_down(self.gap)
        self.sync_t = 0.0
      if cam == self.gap:
        self.syncing = False
      elif enabled:
        self.sync_t += dt
        if self.sync_t > SYNC_GIVE_UP:  # 버튼이 안 먹음 → 예전처럼 카메라 단계를 따름
          self.syncing = False
          self.gap = cam
          return self.gap != old, False
    elif cam != prev and cam != self.gap:  # 맞춰진 뒤 운전자가 버튼으로 바꿈
      self.gap = cam

    changed = self.gap != old
    return changed, changed
