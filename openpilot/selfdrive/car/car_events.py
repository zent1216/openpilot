from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.interfaces import MAX_CTRL_SPEED
from opendbc.car.toyota.values import ToyotaFlags

from openpilot.selfdrive.selfdrived.events import Events

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
EventName = log.OnroadEvent.EventName
NetworkLocation = structs.CarParams.NetworkLocation


JP_LONG_TEST_MAX = 100. / 3.6  # 준파일럿: PV5 롱컨 시험 최고 속도 (m/s)


class CarEvents:
  def __init__(self, CP: structs.CarParams):
    self.CP = CP

    self.steering_unpressed = 0
    # 준파일럿: 조향만 단독(LFA 버튼). 브레이크·크루즈 해제에도 조향 유지
    self.lat_only_capable = CP.carFingerprint == "KIA_PV5"
    self.lat_only = False
    self.lat_only_frames = 0
    self.jp_cam_off_frames = 0
    self.jp_btn_wait = 0
    self.jp_ok_resume = False  # 준파일럿: 일시정지/재개 버튼을 순정 일시정지 중에 눌렀음
    self.low_speed_alert = False
    self.no_steer_warning = False
    self.silent_steer_warning = True

  def update(self, CS: car.CarState, CS_prev: car.CarState, CC: car.CarControl):
    if self.CP.brand in ('body', 'mock'):
      return Events()

    events = self.create_common_events(CS, CS_prev, CC)

    if self.CP.brand == 'chrysler':
      # Low speed steer alert hysteresis logic
      if self.CP.minSteerSpeed > 0. and CS.vEgo < (self.CP.minSteerSpeed + 0.5):
        self.low_speed_alert = True
      elif CS.vEgo > (self.CP.minSteerSpeed + 1.):
        self.low_speed_alert = False
      if self.low_speed_alert:
        events.add(EventName.belowSteerSpeed)

    elif self.CP.brand == 'honda':
      if self.CP.pcmCruise and CS.vEgo < self.CP.minEnableSpeed:
        events.add(EventName.belowEngageSpeed)

      if self.CP.pcmCruise:
        # we engage when pcm is active (rising edge)
        if CS.cruiseState.enabled and not CS_prev.cruiseState.enabled:
          events.add(EventName.pcmEnable)
        elif not CS.cruiseState.enabled and (CC.actuators.accel >= 0. or not self.CP.openpilotLongitudinalControl):
          # it can happen that car cruise disables while comma system is enabled: need to
          # keep braking if needed or if the speed is very low
          if CS.vEgo < self.CP.minEnableSpeed + 2.:
            # non loud alert if cruise disables below 25mph as expected (+ a little margin)
            events.add(EventName.speedTooLow)
          else:
            events.add(EventName.cruiseDisabled)
      if self.CP.minEnableSpeed > 0 and CS.vEgo < 0.001:
        events.add(EventName.manualRestart)

    elif self.CP.brand == 'toyota':
      # TODO: when we check for unexpected disengagement, check gear not S1, S2, S3
      if self.CP.openpilotLongitudinalControl:
        # Only can leave standstill when planner wants to move
        if CS.cruiseState.standstill and not CS.brakePressed and (CC.cruiseControl.resume or self.CP.flags & ToyotaFlags.HYBRID.value):
          events.add(EventName.resumeRequired)
        if CS.vEgo < self.CP.minEnableSpeed:
          events.add(EventName.belowEngageSpeed)
          if CC.actuators.accel > 0.3:
            # some margin on the actuator to not false trigger cancellation while stopping
            events.add(EventName.speedTooLow)
          if CS.vEgo < 0.001:
            # while in standstill, send a user alert
            events.add(EventName.manualRestart)

    elif self.CP.brand == 'gm':
      # Enabling at a standstill with brake is allowed
      # TODO: verify 17 Volt can enable for the first time at a stop and allow for all GMs
      if CS.vEgo < self.CP.minEnableSpeed and not (CS.standstill and CS.brakePressed and
                                                   self.CP.networkLocation == NetworkLocation.fwdCamera):
        events.add(EventName.belowEngageSpeed)
      if CS.cruiseState.standstill:
        events.add(EventName.resumeRequired)

    elif self.CP.brand == 'volkswagen':
      if self.CP.openpilotLongitudinalControl:
        if CS.vEgo < self.CP.minEnableSpeed + 0.5:
          events.add(EventName.belowEngageSpeed)
        if CC.enabled and CS.vEgo < self.CP.minEnableSpeed:
          events.add(EventName.speedTooLow)

      # TODO: this needs to be implemented generically in carState struct
      # if CC.eps_timer_soft_disable_alert:
      #   events.add(EventName.steerTimeLimit)

    return events

  def _update_lat_only(self, CS, CC, events) -> None:
    """준파일럿: LFA 버튼으로 조향만 켜고 끈다. 크루즈가 켜질 때도 조향만 모드로 들어가 브레이크·해제에도 조향 유지."""
    enabled = bool(getattr(CC, "enabled", False))
    self.lat_only_frames += 1
    for b in CS.buttonEvents:
      if b.type == ButtonType.lkas and b.pressed:
        if enabled:
          self.lat_only = False
          events.add(EventName.buttonCancel)
        else:
          self.lat_only = True
          self.lat_only_frames = 0
          events.add(EventName.buttonEnable)
    if CS.cruiseState.enabled:
      self.lat_only = True
      self.lat_only_frames = 0
    if self.CP.openpilotLongitudinalControl:
      # 롱컨: 켜고 끄는 건 순정(카메라) 크루즈를 그대로 따라감 → 계기판 크루즈 표시와 항상 같음.
      # 버튼(크루즈·SET·RES·취소)은 카메라가 순정과 똑같이 처리하고, 오파는 그 결과만 봄.
      cam = bool(getattr(CS, "junpilotCamCruise", False))
      cruise_btn_up = any(b.type in (ButtonType.mainCruise, ButtonType.accelCruise, ButtonType.decelCruise,
                                     ButtonType.setCruise, ButtonType.resumeCruise) and not b.pressed for b in CS.buttonEvents)
      # 크루즈 일시정지/재개 버튼(가운데, 취소 자리): 순정이 일시정지일 때 누르면 순정이 다시 켜짐 → 오파도 같이 켬.
      # 순정이 켜져 있을 때 누르면 일시정지라서 켜지 않음 (판다도 누를 때 순정 상태로 똑같이 판단)
      for b in CS.buttonEvents:
        if b.type == ButtonType.cancel and b.pressed:
          self.jp_ok_resume = not cam and bool(getattr(CS.cruiseState, "available", False))
      ok_up = any(b.type == ButtonType.cancel and not b.pressed for b in CS.buttonEvents) and self.jp_ok_resume
      if any(b.type == ButtonType.cancel and not b.pressed for b in CS.buttonEvents):
        self.jp_ok_resume = False
      cruise_btn_up = cruise_btn_up or ok_up
      # 버튼을 뗀 뒤 1초 안에 순정 크루즈가 켜져 있으면 켬 (판다도 버튼을 뗄 때 허용하므로 그 뒤에 켜야 함)
      self.jp_btn_wait = int(1.0 / DT_CTRL) if cruise_btn_up else max(self.jp_btn_wait - 1, 0)
      if cam and self.jp_btn_wait > 0:
        self.jp_btn_wait = 0
        if not enabled:
          self.lat_only = False
          events.add(EventName.buttonEnable)
        elif self.lat_only:
          self.lat_only = False
          events.add(EventName.junpilotLongEngage)
      self.jp_cam_off_frames = 0 if cam else self.jp_cam_off_frames + 1
      if enabled and not self.lat_only and (CS.brakePressed or self.jp_cam_off_frames > int(0.2 / DT_CTRL)):
        # 브레이크(바로) 또는 순정 크루즈가 꺼지거나 멈춤 → 롱컨만 끄고 조향은 유지
        self.lat_only = True
        self.lat_only_frames = 0
        events.add(EventName.junpilotLongDisengage)
      if enabled and self.lat_only:
        events.add(EventName.gasPressedOverride)  # 가속·감속은 안 함 (overrideLongitudinal)
    # 다른 이유로 꺼졌으면 상태 정리 (켜는 순간 1초는 기다림)
    if self.lat_only and not enabled and self.lat_only_frames > int(1.0 / DT_CTRL):
      self.lat_only = False

  def create_common_events(self, CS: structs.CarState, CS_prev: car.CarState, CC=None):
    events = Events()

    CI = interfaces[self.CP.carFingerprint]
    # TODO: cleanup the honda-specific logic
    pcm_enable = self.CP.pcmCruise and self.CP.brand != 'honda'
    # TODO: on some hyundai cars, the cancel button is also the pause/resume button,
    # so only use it for cancel when running openpilot longitudinal
    allow_button_cancel = self.CP.brand != 'hyundai'

    if CS.doorOpen:
      events.add(EventName.doorOpen)
    if CS.seatbeltUnlatched:
      events.add(EventName.seatbeltNotLatched)
    # 준파일럿: 인게이지 중 P·N단에 넣으면 경고 없이 조용히 해제 (매번 '기어 D 아님' 경고가 거슬림)
    park_off = self.lat_only_capable and CS.gearShifter in (GearShifter.park, GearShifter.neutral) and bool(getattr(CC, "enabled", False))
    if park_off:
      self.lat_only = False
      events.add(EventName.buttonCancel)
    elif CS.gearShifter != GearShifter.drive and CS.gearShifter not in CI.DRIVABLE_GEARS:
      events.add(EventName.wrongGear)
    # 준파일럿 PV5 롱컨 시험: 100km/h까지만. 넘으면 경고, 105km/h 넘게 켜져 있으면 해제
    if self.lat_only_capable and self.CP.openpilotLongitudinalControl and not self.lat_only:
      if CS.vEgo > JP_LONG_TEST_MAX + 5. / 3.6 and bool(getattr(CC, "enabled", False)):
        events.add(EventName.cruiseDisabled)
      elif CS.vEgo > JP_LONG_TEST_MAX:
        events.add(EventName.speedTooHigh)
    if CS.gearShifter == GearShifter.reverse:
      events.add(EventName.reverseGear)
    if not CS.cruiseState.available:
      events.add(EventName.wrongCarMode)
    if CS.espDisabled:
      events.add(EventName.espDisabled)
    if CS.espActive:
      events.add(EventName.espActive)
    if CS.stockFcw:
      events.add(EventName.stockFcw)
    if CS.stockAeb:
      events.add(EventName.stockAeb)
    if CS.stockLkas:
      events.add(EventName.stockLkas)
    if CS.vEgo > MAX_CTRL_SPEED:
      events.add(EventName.speedTooHigh)
    if CS.cruiseState.nonAdaptive:
      events.add(EventName.wrongCruiseMode)
    if CS.brakeHoldActive and self.CP.openpilotLongitudinalControl:
      events.add(EventName.brakeHold)
    if CS.parkingBrake:
      events.add(EventName.parkBrake)
    if CS.accFaulted:
      events.add(EventName.accFaulted)
    if CS.carNotReady:
      events.add(EventName.carNotReady)
    if CS.steeringPressed:
      events.add(EventName.steerOverride)
    if CS.steeringDisengage and not CS_prev.steeringDisengage:
      events.add(EventName.steerDisengage)
    if CS.brakePressed and CS.standstill:
      events.add(EventName.preEnableStandstill)
    if CS.gasPressed:
      events.add(EventName.gasPressedOverride)
    if CS.vehicleSensorsInvalid:
      events.add(EventName.vehicleSensorsInvalid)
    if CS.invalidLkasSetting:
      events.add(EventName.invalidLkasSetting)
    if CS.lowSpeedAlert:
      events.add(EventName.belowSteerSpeed)
    jp_cam_follow = self.lat_only_capable and self.CP.openpilotLongitudinalControl
    if CS.buttonEnable and not jp_cam_follow:
      events.add(EventName.buttonEnable)

    # Handle cancel button presses
    for b in CS.buttonEvents:
      # Disable on rising and falling edge of cancel for both stock and OP long
      # TODO: only check the cancel button with openpilot longitudinal on all brands to match panda safety
      if b.type == ButtonType.cancel and (allow_button_cancel or not self.CP.pcmCruise) and not jp_cam_follow:
        events.add(EventName.buttonCancel)

    # Handle permanent and temporary steering faults
    self.steering_unpressed = 0 if CS.steeringPressed else self.steering_unpressed + 1
    if CS.steerFaultTemporary:
      if CS.steeringPressed and (not CS_prev.steerFaultTemporary or self.no_steer_warning):
        self.no_steer_warning = True
      else:
        self.no_steer_warning = False

        # if the user overrode recently, show a less harsh alert
        if self.silent_steer_warning or CS.standstill or self.steering_unpressed < int(1.5 / DT_CTRL):
          self.silent_steer_warning = True
          events.add(EventName.steerTempUnavailableSilent)
        else:
          events.add(EventName.steerTempUnavailable)
    else:
      self.no_steer_warning = False
      self.silent_steer_warning = False
    if CS.steerFaultPermanent:
      events.add(EventName.steerUnavailable)

    # we engage when pcm is active (rising edge)
    # enabling can optionally be blocked by the car interface
    if self.lat_only_capable:
      self._update_lat_only(CS, CC, events)
    if pcm_enable:
      if CS.cruiseState.enabled and not CS_prev.cruiseState.enabled and not CS.blockPcmEnable:
        events.add(EventName.pcmEnable)
      elif not CS.cruiseState.enabled and not self.lat_only:
        events.add(EventName.pcmDisable)

    return events
