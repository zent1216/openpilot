import sys
import types

# 장치 전용 라이브러리가 없는 PC에서도 이벤트 로직만 시험할 수 있게 Events를 가짜로 바꿈
class _Events:
  def __init__(self):
    self.names = []

  def add(self, name, static=False):
    self.names.append(name)


_fake = types.ModuleType("openpilot.selfdrive.selfdrived.events")
_fake.Events = _Events
sys.modules.setdefault("openpilot.selfdrive.selfdrived.events", _fake)

from opendbc.car import structs
from opendbc.car.hyundai.interface import CarInterface
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents

EventName = log.OnroadEvent.EventName
BT = structs.CarState.ButtonEvent.Type


def _cp():
  return CarInterface.get_params("KIA_PV5", {b: {} for b in range(8)}, [], False, False, False)


def _cs(lkas=False, cruise=False):
  cs = structs.CarState()
  cs.cruiseState.available = True
  cs.cruiseState.enabled = cruise
  cs.gearShifter = structs.CarState.GearShifter.drive
  if lkas:
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=BT.lkas, pressed=True)]
  return cs


class CC:
  def __init__(self, enabled):
    self.enabled = enabled


def names(ev):
  return set(ev.names)


def test_lfa_button_enables_and_keeps_without_cruise():
  ce = CarEvents(_cp())
  ev = ce.update(_cs(lkas=True), _cs(), CC(False))
  assert EventName.buttonEnable in names(ev)
  # 크루즈 없이 켜져 있어도 pcmDisable 없음
  for _ in range(300):
    ev = ce.update(_cs(), _cs(), CC(True))
    assert EventName.pcmDisable not in names(ev)
  # 다시 누르면 꺼짐
  ev = ce.update(_cs(lkas=True), _cs(), CC(True))
  assert EventName.buttonCancel in names(ev)
  ev = ce.update(_cs(), _cs(), CC(False))
  assert EventName.pcmDisable in names(ev)


def test_cruise_enable_then_cancel_keeps_steering():
  ce = CarEvents(_cp())
  ce.update(_cs(cruise=True), _cs(), CC(False))
  ev = ce.update(_cs(cruise=False), _cs(cruise=True), CC(True))
  assert EventName.pcmDisable not in names(ev)


def test_other_cars_unchanged():
  cp = CarInterface.get_params("KIA_EV6", {b: {} for b in range(8)}, [], False, False, False)
  ce = CarEvents(cp)
  ev = ce.update(_cs(lkas=True), _cs(), CC(False))
  assert EventName.buttonEnable not in names(ev)


def test_park_disengages_quietly():
  """인게이지 중 P단: '기어 D 아님' 경고 대신 조용히 해제."""
  ce = CarEvents(_cp())
  cs = _cs()
  cs.gearShifter = structs.CarState.GearShifter.park
  ev = names(ce.update(cs, _cs(), CC(True)))
  assert EventName.buttonCancel in ev and EventName.wrongGear not in ev
  ev = names(ce.update(cs, cs, CC(False)))
  assert EventName.wrongGear in ev  # 꺼진 뒤엔 켜기만 막음 (경고 소리 없음)


def test_neutral_disengages_quietly():
  """인게이지 중 N단도 P단처럼 조용히 해제."""
  ce = CarEvents(_cp())
  cs = _cs()
  cs.gearShifter = structs.CarState.GearShifter.neutral
  ev = names(ce.update(cs, _cs(), CC(True)))
  assert EventName.buttonCancel in ev and EventName.wrongGear not in ev


def _cp_long():
  return CarInterface.get_params("KIA_PV5", {b: {} for b in range(8)}, [], True, False, False)


def test_long_lfa_is_lateral_only_then_set_starts_long():
  ce = CarEvents(_cp_long())
  ev = names(ce.update(_cs(lkas=True), _cs(), CC(False)))
  assert EventName.buttonEnable in ev and ce.lat_only
  ev = names(ce.update(_cs(), _cs(), CC(True)))
  assert EventName.gasPressedOverride in ev  # 조향만: 가속·감속 안 함
  cs = _cs()
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=BT.decelCruise, pressed=False)]  # SET 뗌
  ev = names(ce.update(cs, _cs(), CC(True)))
  assert not ce.lat_only and EventName.gasPressedOverride not in ev
  # 롱컨 중 브레이크: 롱컨만 끄고 조향 유지
  cs = _cs()
  cs.brakePressed = True
  ev = names(ce.update(cs, _cs(), CC(True)))
  assert ce.lat_only and EventName.gasPressedOverride in ev


def test_long_start_and_brake_sounds():
  ce = CarEvents(_cp_long())
  ce.update(_cs(lkas=True), _cs(), CC(False))
  cs = _cs()
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=BT.accelCruise, pressed=False)]
  assert EventName.junpilotLongEngage in names(ce.update(cs, _cs(), CC(True)))
  cs = _cs()
  cs.brakePressed = True
  assert EventName.junpilotLongDisengage in names(ce.update(cs, _cs(), CC(True)))


def _main(pressed=False):
  cs = _cs()
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=BT.mainCruise, pressed=pressed)]
  return cs


def test_long_main_button_engages_and_cancels():
  ce = CarEvents(_cp_long())
  # 누르는 동안은 아무 일 없고, 떼면 바로 켜짐 (롱컨)
  assert EventName.buttonEnable not in names(ce.update(_main(True), _cs(), CC(False)))
  assert EventName.buttonEnable in names(ce.update(_main(), _cs(), CC(False)))
  assert not ce.lat_only
  # 롱컨 중에 다시 누르면 꺼짐
  assert EventName.buttonCancel in names(ce.update(_main(), _cs(), CC(True)))
  # 조향만(LFA) 중에 누르면 롱컨 시작
  ce = CarEvents(_cp_long())
  ce.update(_cs(lkas=True), _cs(), CC(False))
  assert EventName.junpilotLongEngage in names(ce.update(_main(), _cs(), CC(True)))
  assert not ce.lat_only


def test_stock_cruise_main_button_unchanged():
  ce = CarEvents(_cp())
  ev = names(ce.update(_main(), _cs(), CC(False)))
  assert EventName.buttonEnable not in ev
