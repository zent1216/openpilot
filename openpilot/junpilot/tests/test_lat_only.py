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


def _lcs(cam=False, btn=None, pressed=False, brake=False, lkas=False):
  cs = _cs(lkas=lkas)
  cs.junpilotCamCruise = cam
  cs.brakePressed = brake
  if btn is not None:
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=btn, pressed=pressed)]
  return cs


def _main(pressed=False):
  return _lcs(btn=BT.mainCruise, pressed=pressed)


def test_long_lfa_is_lateral_only_then_set_starts_long():
  ce = CarEvents(_cp_long())
  ev = names(ce.update(_lcs(lkas=True), _cs(), CC(False)))
  assert EventName.buttonEnable in ev and ce.lat_only
  ev = names(ce.update(_lcs(), _cs(), CC(True)))
  assert EventName.gasPressedOverride in ev  # 조향만: 가속·감속 안 함
  # SET 뗌 → 순정 크루즈가 켜지면 롱컨 시작 (소리)
  ev = names(ce.update(_lcs(cam=False, btn=BT.decelCruise), _cs(), CC(True)))
  assert ce.lat_only  # 아직 순정이 안 켜짐
  ev = names(ce.update(_lcs(cam=True), _cs(), CC(True)))
  assert not ce.lat_only and EventName.junpilotLongEngage in ev and EventName.gasPressedOverride not in ev
  # 롱컨 중 브레이크: 롱컨만 끄고 조향 유지 (소리)
  ev = names(ce.update(_lcs(cam=True, brake=True), _cs(), CC(True)))
  assert ce.lat_only and EventName.junpilotLongDisengage in ev and EventName.gasPressedOverride in ev


def test_long_follows_stock_cruise():
  ce = CarEvents(_cp_long())
  # 크루즈 버튼: 누르는 동안 순정이 켜져도 아직 안 켬, 떼면 켬
  assert EventName.buttonEnable not in names(ce.update(_lcs(cam=True, btn=BT.mainCruise, pressed=True), _cs(), CC(False)))
  assert EventName.buttonEnable in names(ce.update(_lcs(cam=True, btn=BT.mainCruise), _cs(), CC(False)))
  assert not ce.lat_only
  # 순정 크루즈가 꺼지면(크루즈 버튼으로 끔) 롱컨만 끄고 조향 유지 → 계기판과 같음
  for _ in range(30):
    ce.update(_lcs(cam=False), _cs(), CC(True))
  assert ce.lat_only
  # 순정 크루즈가 꺼진 채로 버튼만 누르면(순정이 안 켜짐) 오파도 롱컨 안 켬
  ce.update(_lcs(cam=False, btn=BT.accelCruise), _cs(), CC(True))
  assert ce.lat_only
  # 다시 크루즈 버튼 → 순정 켜짐 → 롱컨
  assert EventName.junpilotLongEngage in names(ce.update(_lcs(cam=True, btn=BT.mainCruise), _cs(), CC(True)))
  # 순정이 꺼져 있으면 버튼만으로는 처음부터 켜지지 않음
  ce = CarEvents(_cp_long())
  assert EventName.buttonEnable not in names(ce.update(_lcs(cam=False, btn=BT.mainCruise), _cs(), CC(False)))
  # 취소 버튼은 순정이 처리 (오파가 직접 다 끄지 않음)
  ce = CarEvents(_cp_long())
  ce.update(_lcs(cam=True, btn=BT.mainCruise), _cs(), CC(False))
  assert EventName.buttonCancel not in names(ce.update(_lcs(cam=True, btn=BT.cancel), _cs(), CC(True)))


def test_stock_cruise_main_button_unchanged():
  ce = CarEvents(_cp())
  ev = names(ce.update(_main(), _cs(), CC(False)))
  assert EventName.buttonEnable not in ev


def test_ok_button_resumes_from_pause_like_stock():
  # 실차 로그(12/1): 브레이크로 순정 일시정지(ACCMode 4) → 일시정지/재개(가운데) 버튼 → 순정이 다시 켜짐. 오파도 같이 켜져야 함
  ce = CarEvents(_cp_long())
  ce.update(_lcs(cam=True, btn=BT.mainCruise), _cs(), CC(False))
  ev = names(ce.update(_lcs(cam=True, brake=True), _cs(), CC(True)))
  assert ce.lat_only and EventName.junpilotLongDisengage in ev
  ce.update(_lcs(cam=False), _cs(), CC(True))
  # 일시정지/재개 누름(순정 일시정지 중) → 뗌 → 순정이 켜지면 롱컨 다시 켬
  ce.update(_lcs(cam=False, btn=BT.cancel, pressed=True), _cs(), CC(True))
  ce.update(_lcs(cam=False, btn=BT.cancel), _cs(), CC(True))
  assert ce.lat_only
  ev = names(ce.update(_lcs(cam=True), _cs(), CC(True)))
  assert not ce.lat_only and EventName.junpilotLongEngage in ev
  # 켜진 상태에서 누르면 일시정지: 떼는 순간 순정이 아직 켜져 있어도 다시 켜지 않고, 순정이 멈추면 롱컨 끔
  ce.update(_lcs(cam=True, btn=BT.cancel, pressed=True), _cs(), CC(True))
  ev = names(ce.update(_lcs(cam=True, btn=BT.cancel), _cs(), CC(True)))
  assert EventName.junpilotLongEngage not in ev
  for _ in range(30):
    ce.update(_lcs(cam=False), _cs(), CC(True))
  assert ce.lat_only
  # 조향만(LFA) 상태에서 순정이 켜져 있을 때 일시정지/재개를 눌러도 롱컨이 잠깐 켜지지 않음
  ce.update(_lcs(cam=True, btn=BT.cancel, pressed=True), _cs(), CC(True))
  ev = names(ce.update(_lcs(cam=True, btn=BT.cancel), _cs(), CC(True)))
  assert ce.lat_only and EventName.junpilotLongEngage not in ev
