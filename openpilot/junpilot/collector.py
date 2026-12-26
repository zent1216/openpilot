"""차량 메시지를 읽어 주행 기록기에 넣고, 휴대폰 앱으로 실시간 이벤트를 보낸다 (관리 페이지 서버의 스레드)."""
import json
import math
import os
import queue
import threading
import logging
import time

from openpilot.junpilot import store
from openpilot.junpilot.driving_scene import fresh, scene_json
from openpilot.junpilot.tracker import DriveTracker, Snapshot
from openpilot.junpilot.traffic import GREEN, NONE, RED, TrafficLight

log = logging.getLogger("junpilot")

STATE_INTERVAL = 0.5
DEBUG_PATH = os.getenv("JUNPILOT_SPEED_DEBUG", "/dev/shm/junpilot_speed.json")


CHECKPOINT_INTERVAL = 30.0  # 주행 기록 중간 저장 간격(초)


def drives_dir() -> str:
  return os.path.join(store.data_dir(), "drives")


class Broadcaster:
  """서버 전송 이벤트(SSE) 구독자에게 메시지를 나눠 준다."""
  def __init__(self, maxsize: int = 200):
    self.lock = threading.Lock()
    self.clients: list[queue.Queue] = []
    self.maxsize = maxsize

  def subscribe(self) -> queue.Queue:
    q: queue.Queue = queue.Queue(self.maxsize)
    with self.lock:
      self.clients.append(q)
    return q

  def unsubscribe(self, q: queue.Queue):
    with self.lock:
      if q in self.clients:
        self.clients.remove(q)

  def publish(self, kind: str, data: dict):
    msg = f"event: {kind}\ndata: {json.dumps(data, ensure_ascii=False)}\n\n"
    with self.lock:
      for q in self.clients:
        try:
          q.put_nowait(msg)
        except queue.Full:
          pass  # 느린 구독자는 건너뜀


def read_speed_debug() -> dict:
  try:
    with open(DEBUG_PATH) as f:
      d = json.load(f)
    if time.monotonic() - d.get("mono", 0) > 2.0:
      return {}
    return d
  except (OSError, ValueError):
    return {}


def snapshot_from(sm, dbg: dict, t: float | None = None) -> Snapshot:
  cs, ss = sm['carState'], sm['selfdriveState']
  lead = sm['radarState'].leadOne
  v = cs.vEgo
  yaw = sm['modelV2'].orientationRate.z
  return Snapshot(
    t=time.monotonic() if t is None else t, onroad=sm['deviceState'].started, v=v, engaged=ss.enabled,
    cruise_on=cs.cruiseState.enabled, cam_cruise=bool(getattr(cs, 'junpilotCamCruise', False)), set_speed=cs.cruiseState.speed,
    target=sm['carControl'].cruiseControl.junpilotTargetSpeed,
    driver_set=dbg.get("driver_set", 0.0), curve_limit=dbg.get("curve", 0.0),
    navi_kind=cs.junpilotNaviKind if cs.junpilotNaviLimit > 0 else int(dbg.get("navi_kind", 0)),
    navi_limit=cs.junpilotNaviLimit if cs.junpilotNaviLimit > 0 else float(dbg.get("navi_limit", 0.0)),
    lead=lead.present, lead_d=lead.dRel, lead_v=lead.vLead, lead_a=lead.aLeadK,
    blinker_l=cs.leftBlinker, blinker_r=cs.rightBlinker, bsm_l=cs.leftBlindspot, bsm_r=cs.rightBlindspot,
    gas=cs.gasPressed, brake=cs.brakePressed, driver_button=len(cs.buttonEvents) > 0,
    gap=cs.junpilotCruiseGap, lat_acc=(yaw[0] * v) if len(yaw) else 0.0,
    v_cluster=cs.vEgoCluster,
  )


_cal = [1.03, 0.0]


def _speed_cal() -> float:
  now = time.monotonic()
  if now - _cal[1] > 2.0:  # 설정 파일은 2초에 한 번만 읽음
    _cal[1] = now
    try:
      _cal[0] = min(max(int(store.get_settings().get("speed_cal", 103)), 95), 110) / 100.0
    except Exception:
      pass
  return _cal[0]


def state_json(s: Snapshot) -> dict:
  k = 3.6
  # 계기판 속도: PV5(CAN-FD)는 계기판 속도 신호가 없어 vEgoCluster 가 실제 속도와 같음 → 보정 비율을 곱함 (표시 전용)
  cal = _speed_cal()
  return {"onroad": s.onroad, "kph": round(s.v * k * cal), "engaged": s.engaged, "cruise": bool(s.cruise_on or s.cam_cruise),
          "set": round(s.set_speed * k), "target": round(s.target * k), "driver_set": round(s.driver_set * k),
          "curve": round(s.curve_limit * k), "navi_kind": s.navi_kind, "navi_limit": round(s.navi_limit * k),
          "lead": s.lead, "lead_d": round(s.lead_d, 1), "lead_kph": round(s.lead_v * k), "gap": s.gap,
          "traffic": 0, "bsm_l": s.bsm_l, "bsm_r": s.bsm_r, "blinker_l": s.blinker_l, "blinker_r": s.blinker_r}


def display_inputs(sm, now: float) -> dict:
  if not fresh(sm, "carState", now):
    return {}
  cs = sm["carState"]
  result = {"display_brake": bool(cs.brakePressed), "display_gas_on": bool(cs.gasPressed)}
  angle = getattr(cs, "steeringAngleDeg", None)
  if angle is not None and math.isfinite(angle) and abs(angle) <= 1080:
    result["display_angle"] = round(angle, 1)
  gas = getattr(cs, "gas", None)
  if gas is not None and math.isfinite(gas) and 0 <= gas <= 1 and (gas > 0 or not cs.gasPressed):
    result["display_gas_pct"] = round(gas * 100)
  return result


CAR_HALF_WIDTH = 1.895 / 2   # PV5 차폭 (거울 제외)
_view = [1.0, 0.0]


def _view_scale() -> float:
  """PV5는 카메라가 높아 모델이 거리를 약 10% 작게 본다. '카메라 높이 맞추기'가 꺼져 있으면 표시할 때만 되돌린다."""
  now = time.monotonic()
  if _view[1] == 0.0 or now - _view[1] > 2.0:
    _view[1] = now
    try:
      from openpilot.junpilot.cam_height import KEY, SQUEEZE
      _view[0] = 1.0 if store.get_settings().get(KEY, False) else SQUEEZE
    except Exception:
      _view[0] = 1.0
  return _view[0]


def display_lane(sm, now: float) -> dict:
  """보조 화면 표시 전용: 차 옆면에서 양쪽 차선까지 남은 거리(cm). 안 보이는 쪽은 뺀다. 조향에는 쓰지 않음."""
  if not fresh(sm, "modelV2", now):
    return {}
  md = sm["modelV2"]
  lines, probs = md.laneLines, md.laneLineProbs
  if len(lines) < 3 or len(probs) < 3:
    return {}
  result = {}
  for key, i, side in (("display_lane_l", 1, -1.0), ("display_lane_r", 2, 1.0)):  # 차선 y는 오른쪽이 +
    if len(lines[i].y) == 0 or not probs[i] >= 0.5:
      continue
    y = float(lines[i].y[0])
    if math.isfinite(y):
      result[key] = max(0, min(255, round((side * y / _view_scale() - CAR_HALF_WIDTH) * 100)))
  return result


PARKED_FILE = "/dev/shm/junpilot_parked"  # 매니저가 보고 P단 정차 중에도 업데이트 프로그램을 돌림


def _touch_parked():
  try:
    with open(PARKED_FILE, "w"):
      pass
  except OSError:
    pass


def parked_recently(max_age: float = 2.0) -> bool:
  """콤마가 켜진 채 P단에 멈춰 있음 (최근 2초 안에 확인됨)."""
  try:
    return time.time() - os.path.getmtime(PARKED_FILE) < max_age
  except OSError:
    return False


def live_transfer_healthy(sm):
  try:
    return (sm.alive['deviceState'] and sm.alive['modelV2'] and sm.valid['modelV2']
            and int(sm['deviceState'].thermalStatus.raw) < 2 and sm['modelV2'].frameDropPerc < 2.0)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def live_video_rate(sm):
  """On-road video bytes/s. Never infer spare capacity from missing temperature."""
  if not live_transfer_healthy(sm):
    return 0
  d = sm['deviceState']
  temps = [getattr(d, 'maxTempC', 0), *getattr(d, 'cpuTempC', ()), *getattr(d, 'gpuTempC', ())]
  peak = max((t for t in temps if math.isfinite(t) and t > 0), default=0)
  drop = sm['modelV2'].frameDropPerc
  if not peak or peak >= 80 or drop >= 1 or d.thermalStatus.raw == 1:
    return 512 * 1024
  if peak >= 75 or drop >= 0.5:
    return 1024 * 1024
  return 2 * 1024 * 1024


class VideoBudget:
  def __init__(self):
    self.rate = self.recover_at = 0

  def update(self, target, now):
    # Fall immediately, require five continuous seconds before increasing.
    if target <= self.rate:
      self.recover_at = now + 5
      self.rate = target
    elif now >= self.recover_at:
      self.rate = target
    return self.rate


class Collector:
  def __init__(self, broadcaster: Broadcaster, issue_log=None):
    self.bc = broadcaster
    self.video_budget = VideoBudget()
    self.tracker = DriveTracker(save_dir=drives_dir())
    self.last_state: dict = {}
    self.last_calibration: dict = {}
    self.parked = False      # P단에 멈춰 있음 (설정 변경 허용용)
    self.stopped_n = False   # N단에 멈춰 있음 (가감속 관련 설정만 허용, junpilot/live_settings.py)
    self.parked_t = 0.0
    self.gear = ""
    self._last_state_t = 0.0
    self._last_ckpt_t = 0.0
    self.traffic = TrafficLight()
    self._red_since: float | None = None
    self._red_said = False
    self._traffic_said_t: dict = {}
    self.thread: threading.Thread | None = None
    self.last_error = ""  # 관리 화면 진단용
    from openpilot.junpilot.issues import Detector, IssueLog
    self.issues = issue_log if issue_log is not None else IssueLog()
    self.issue_detector = Detector()
    self.issue_frame = None
    from openpilot.junpilot.ambient import Ambient
    self.ambient = Ambient()

  def run(self):
    import openpilot.cereal.messaging as messaging
    # 100Hz carState에 맞춰 매번 깨지 않고 0.1초마다 최신 메시지만 읽음 (콤마 부하 줄이기)
    sm = messaging.SubMaster(['carState', 'selfdriveState', 'radarState', 'carControl', 'modelV2', 'deviceState', 'extrinsicsCalibration', 'radarTracks',
                              'wideRoadCameraState'],
                             ignore_alive=['radarTracks', 'wideRoadCameraState'], ignore_valid=['radarTracks', 'wideRoadCameraState'],
                             ignore_avg_freq=['radarTracks', 'wideRoadCameraState'])
    while True:
      time.sleep(0.1)  # 10Hz로 처리
      sm.update(0)
      now = time.monotonic()
      if sm.updated['extrinsicsCalibration'] and sm.valid['extrinsicsCalibration']:
        cal = sm['extrinsicsCalibration']
        self.last_calibration = {"rpy": list(cal.rpyCalib), "status": str(cal.calStatus),
                                 "percent": cal.calPerc, "received_at": now}
      if not sm.seen['deviceState']:
        continue
      # Keep telemetry out of the HTTP worker. A stale sample disables live transfer.
      target = live_video_rate(sm)
      self.video_rate = self.video_budget.update(target, now)
      self.transfer_until = now + 0.5 if self.video_rate else 0
      # P단 정차 판단은 다른 처리와 분리 (아래에서 오류가 나도 설정 잠금 판단은 계속 돌아야 함)
      try:
        if sm.seen['carState'] and sm.alive['carState']:
          cs = sm['carState']
          gear = str(cs.gearShifter).split('.')[-1].lower()
          self.gear = gear
          self.parked = gear == "park" and cs.vEgo < 0.3  # N단은 굴러갈 수 있어 제외
          self.stopped_n = gear == "neutral" and cs.vEgo < 0.3
          self.parked_t = now
          if self.parked:
            _touch_parked()
      except Exception:
        log.exception("준파일럿: 기어 상태 읽기 실패")
      try:
        self._process(sm)
      except Exception as e:
        log.exception("준파일럿: 수집 처리 실패")
        self.last_error = f"{type(e).__name__}: {e}"
        time.sleep(0.5)

  def _process(self, sm):
    snap = snapshot_from(sm, read_speed_debug())
    if sm.updated['wideRoadCameraState']:  # 바깥 밝기 (보조 화면 밝기 자동 조절)
      cam = sm['wideRoadCameraState']
      self.ambient.update(snap.t, float(cam.exposureValPercent), float(cam.gain))
    self._update_traffic(sm, snap)
    for ev in self.tracker.update(snap):
      self.bc.publish("event", ev)
    self._update_issues(sm, snap)
    if self.tracker.last_saved is not None:
      self.bc.publish("drive_saved", {k: v for k, v in self.tracker.last_saved.items() if k != "events"})
      self.tracker.last_saved = None
    if snap.t - self._last_ckpt_t >= CHECKPOINT_INTERVAL:
      self._last_ckpt_t = snap.t
      self.tracker.checkpoint()
    if snap.t - self._last_state_t >= STATE_INTERVAL:
      self._last_state_t = snap.t
      self.last_state = dict(state_json(snap), **display_inputs(sm, snap.t), **display_lane(sm, snap.t),
                             traffic=self.traffic.state, scene=scene_json(sm, snap.t), dark=self.ambient.get(snap.t))
      self.bc.publish("state", self.last_state)

  def _update_issues(self, sm, snap):
    """이상 상황 모으기 (junpilot/issues.py). 여기서 오류가 나도 다른 수집은 계속 돈다."""
    try:
      if snap.onroad:
        from openpilot.junpilot.issues import frame_from
        f = self.issue_frame = frame_from(sm, snap.t)
        for kind, data in self.issue_detector.update(f):
          self.issues.add(kind, f.v, data)
          self.bc.publish("issue", {"type": kind})
      else:
        self.issue_frame = None
      self.issues.flush(snap.t, force=not snap.onroad)
    except Exception:
      log.exception("준파일럿: 이상 상황 기록 실패")

  def _update_traffic(self, sm, snap):
    """신호 상태 추정. 바뀌면 폰에 알림(음성 안내)을 보낸다. 주행 중에만."""
    if not snap.onroad:
      self.traffic.state = 0
      return
    md, lead = sm['modelV2'], sm['radarState'].leadOne
    st = self.traffic.update(snap.t, snap.v, list(md.velocity.x), list(md.position.x), lead.present, lead.dRel)
    # 정지 신호는 1.5초 이어질 때 한 번만 (잠깐 깜빡이는 오인식은 말하지 않음), 같은 안내는 30초에 한 번
    if st == RED:
      self._red_since = self._red_since if self._red_since is not None else snap.t
    else:
      self._red_since = None
    ev_type = None
    if st == RED and snap.t - self._red_since >= 1.5 and not self._red_said:
      ev_type, self._red_said = "traffic_red", True
    elif st == GREEN and self._red_said:
      ev_type, self._red_said = "traffic_green", False
    elif st == NONE and self._red_said and self._red_since is None:
      self._red_said = False
    if ev_type and snap.t - self._traffic_said_t.get(ev_type, -1e9) > 30.0:
      self._traffic_said_t[ev_type] = snap.t
      self.bc.publish("event", {"type": ev_type, "t": round(snap.t, 2), "kph": round(snap.v * 3.6)})

  def gear_info(self) -> dict:
    return {"gear": self.gear, "parked": self.parked, "age": round(time.monotonic() - self.parked_t, 1) if self.parked_t else None}

  def is_parked(self) -> bool:
    return self.parked and time.monotonic() - self.parked_t < 2.0

  def is_stopped_n(self) -> bool:
    return self.stopped_n and time.monotonic() - self.parked_t < 2.0

  def start(self):
    self.thread = threading.Thread(target=self.run, daemon=True, name="junpilot-collector")
    self.thread.start()

