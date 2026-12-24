"""관리 페이지가 장치에 접근하는 부분을 한곳에 모음 (테스트에서는 가짜로 교체)."""
import os
import math
import time
import signal
import subprocess

# 휴대폰/노트북에서 바꿀 수 있는 공식 설정 (모두 정차 중에만 변경 가능)
# 운전자 감시를 끄거나 약하게 하는 항목은 넣지 않는다.
OFFICIAL_SETTINGS = {
  "OpenpilotEnabledToggle": {"type": "bool", "label": "오픈파일럿 사용"},
  "IsLdwEnabled": {"type": "bool", "label": "차선 이탈 경고"},
  "IsMetric": {"type": "bool", "label": "km/h 단위 사용"},
  "DisengageOnAccelerator": {"type": "bool", "label": "가속 페달 밟으면 해제"},
  "AlwaysOnDM": {"type": "bool", "label": "운전자 감시 항상 켜기"},
  "RecordFront": {"type": "bool", "label": "운전자 카메라 녹화"},
  "RecordAudio": {"type": "bool", "label": "소리 녹음"},
  "AlphaLongitudinalEnabled": {"type": "bool", "label": "롱컨 (시험 · 110km/h 이하 · 재부팅 필요)"},
  "LanguageSetting": {"type": "choice_str", "label": "화면 언어", "choices": {"ko": "한국어", "en": "English"}},
}


def calibration_info(rpy, status, percent, pitch_limits, yaw_limits, source=None, age=None):
  """카메라 시선 기준. 양의 pitch는 아래, 양의 yaw는 왼쪽이다."""
  limits = {"pitch": [math.degrees(float(v)) for v in pitch_limits],
            "yaw": [math.degrees(float(v)) for v in yaw_limits]}
  out = {"available": False, "source": source, "age": age, "status": status,
         "percent": None, "angles": None, "limits": limits, "within_limits": None, "adjustment": {}}
  try:
    progress = float(percent)
    if math.isfinite(progress):
      out["percent"] = max(0, min(100, int(progress)))
    if status not in ("calibrated", "recalibrating", "invalid", "uncalibrated"):
      return out
    if status == "uncalibrated" and not out["percent"]:
      return out
    if len(rpy) != 3:
      return out
    angles = dict(zip(("roll", "pitch", "yaw"), (math.degrees(float(v)) for v in rpy)))
    if not all(math.isfinite(v) for v in angles.values()):
      return out
  except (TypeError, ValueError, OverflowError):
    return out
  out["available"] = True
  out["angles"] = angles
  out["within_limits"] = all(limits[axis][0] < angles[axis] < limits[axis][1] for axis in ("pitch", "yaw"))
  # 범위 밖의 축만 0도 기준으로 돌아갈 방향과 참고 조정량을 제시한다.
  for axis in ("pitch", "yaw"):
    if not limits[axis][0] < angles[axis] < limits[axis][1]:
      positive = angles[axis] > 0
      direction = ("up" if positive else "down") if axis == "pitch" else ("right" if positive else "left")
      out["adjustment"][axis] = {"direction": direction, "degrees": abs(angles[axis])}
  return out


# 관리 페이지에서 고를 수 있는 판 (허용 목록 외의 브랜치는 거부)
BRANCHES = {"junpilot": "준파일럿", "junpilot-next": "준파일럿 넥스트", "junpilot-next-codex": "1.0 넥스트 Codex"}


def _s(v) -> str:
  return (v.decode(errors="ignore") if isinstance(v, bytes) else str(v or "")).strip()


class Device:
  def __init__(self):
    from openpilot.common.params import Params
    self.params = Params()

  # ---- 설정 ----
  def get_param(self, key):
    return self.params.get(key, return_default=True)

  def put_param(self, key, value):
    self.params.put(key, value)

  def is_onroad(self) -> bool:
    # 이 버전에는 IsOnroad가 없고 IsOffroad만 있음 (매니저가 시작 시 True, 주행 시작 시 False)
    return not self.params.get_bool("IsOffroad")

  # ---- 새 버전에 들어 있는 것 (받기 전에도 볼 수 있게 GitHub 에서 가져옴) ----
  _nc_cache: tuple = (0.0, None, [])

  def new_commits(self, cur, branch) -> list:
    import json as _json
    import time as _time
    import urllib.request
    cur = cur.decode() if isinstance(cur, bytes) else cur
    branch = branch.decode() if isinstance(branch, bytes) else branch
    if not cur or not branch:
      return []
    t, key, val = Device._nc_cache
    if key == (cur, branch) and _time.monotonic() - t < 120:
      return val
    out = []
    try:
      remote = self.params.get("GitRemote") or b""
      remote = remote.decode() if isinstance(remote, bytes) else remote
      # https://github.com/<주인>/<저장소>(.git) 만 지원
      parts = remote.rstrip("/").removesuffix(".git").split("github.com/")[-1].split("/")
      if len(parts) >= 2:
        url = f"https://api.github.com/repos/{parts[0]}/{parts[1]}/compare/{cur}...{branch}"
        req = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json", "User-Agent": "junpilot"})
        with urllib.request.urlopen(req, timeout=5) as r:
          j = _json.load(r)
        for c in reversed(j.get("commits", [])[-15:]):  # 최신 먼저, 15개까지
          msg = (c.get("commit", {}).get("message") or "").split("\n")[0][:120]
          date = c.get("commit", {}).get("committer", {}).get("date") or ""
          try:  # GitHub 은 UTC → 한국 시각
            from datetime import datetime, timedelta
            date = (datetime.fromisoformat(date.replace("Z", "+00:00")) + timedelta(hours=9)).strftime("%m/%d %H:%M")
          except Exception:
            date = date[:16]
          out.append({"sha": c.get("sha", "")[:7], "msg": msg, "date": date})
    except Exception:
      out = Device._nc_cache[2] if key == (cur, branch) else []
    Device._nc_cache = (_time.monotonic(), (cur, branch), out)
    return out

  # ---- 정보 ----
  def info(self) -> dict:
    out = {k: self.params.get(k) for k in ("Version", "GitBranch", "GitCommit", "DongleId", "UpdaterState",
                                             "UpdaterCurrentDescription", "UpdaterNewDescription")}
    out["UpdateAvailable"] = self.params.get_bool("UpdateAvailable")
    # 재부팅으로 이미 적용돼 새 버전이 지금 버전과 같아졌으면, 남아 있는 '받기 완료' 기록을 지운다
    cur, new = out.get("UpdaterCurrentDescription"), out.get("UpdaterNewDescription")
    if out["UpdateAvailable"] and cur and new and cur == new:
      try:
        self.params.put_bool("UpdateAvailable", False)
        self.params.remove("UpdaterNewDescription")
      except Exception:
        pass
      out["UpdateAvailable"] = False
      out["UpdaterNewDescription"] = None
    out["UpdaterFetchAvailable"] = self.params.get_bool("UpdaterFetchAvailable")
    out["UpdateFailedCount"] = self.params.get("UpdateFailedCount") or 0
    # 확인이 실제로 끝났는지 판단용: 성공하면 시각이 바뀌고, 실패하면 오류가 남음
    lt = self.params.get("LastUpdateTime")
    out["LastUpdateTime"] = str(lt) if lt else None
    ex = self.params.get("LastUpdateException")
    out["LastUpdateException"] = (ex.decode(errors="ignore") if isinstance(ex, bytes) else str(ex))[:300] if ex else None
    # 다른 판으로 바꾸는 중이면 그 판 기준으로 새 내용을 보여준다
    tgt = _s(self.params.get("UpdaterTargetBranch"))
    out["NewCommits"] = self.new_commits(out.get("GitCommit"), tgt if tgt in BRANCHES else out.get("GitBranch"))
    out["car"] = None
    cp_bytes = self.params.get("CarParamsPersistent")
    if cp_bytes:
      from opendbc.car.structs import car
      with car.CarParams.from_bytes(cp_bytes) as CP:
        out["car"] = {
          "fingerprint": CP.carFingerprint,
          "vin": CP.carVin,
          "fingerprintSource": str(CP.fingerprintSource),
          "openpilotLongitudinal": CP.openpilotLongitudinalControl,
          "fw": [{"ecu": str(f.ecu), "address": f.address, "subAddress": f.subAddress,
                  "version": f.fwVersion.hex(), "brand": f.brand, "logging": f.logging} for f in CP.carFw],
        }
    return out


  def calibration(self, live=None) -> dict:
    from openpilot.selfdrive.locationd.calibrationd import PITCH_LIMITS, YAW_LIMITS

    if live:
      age = max(0.0, time.monotonic() - live["received_at"])
      if age < 3.0:
        return calibration_info(live["rpy"], live["status"], live["percent"],
                                PITCH_LIMITS, YAW_LIMITS, source="live", age=round(age, 1))
    raw = self.params.get("CalibrationParams")
    if raw:
      try:
        from openpilot.cereal import log
        with log.Event.from_bytes(raw) as msg:
          cal = msg.extrinsicsCalibration
          return calibration_info(list(cal.rpyCalib), str(cal.calStatus), cal.calPerc,
                                  PITCH_LIMITS, YAW_LIMITS, source="saved")
      except Exception:
        # 오래된 형식이나 손상된 저장값도 관리자 페이지의 나머지 기능에 영향을 주지 않는다.
        pass
    return calibration_info([], "unavailable", None, PITCH_LIMITS, YAW_LIMITS)

  def log_root(self) -> str:
    from openpilot.common.hardware.hw import Paths
    return Paths.log_root()

  def ip_addresses(self) -> list[str]:
    try:
      out = subprocess.run(["ip", "-o", "-4", "addr", "show"], capture_output=True, text=True, timeout=2).stdout
    except Exception:
      return []
    ips = []
    for line in out.splitlines():
      parts = line.split()
      if "inet" in parts:
        ip = parts[parts.index("inet") + 1].split("/")[0]
        if not ip.startswith("127."):
          ips.append(ip)
    return ips

  # ---- 화면 알림 / 업데이트 ----
  def set_pairing_alert(self, show: bool, text: str = ""):
    from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
    set_offroad_alert("Offroad_JunpilotPairing", show, text)

  def check_update(self, download: bool = False) -> bool:
    """공식 업데이터에 신호를 보낸다. SIGUSR1=확인만, SIGHUP=받기까지 (장치 화면의 '업데이트 받기'와 같음)."""
    sig = signal.SIGHUP if download else signal.SIGUSR1
    out = subprocess.run(["pgrep", "-f", "openpilot.system.updated.updated"], capture_output=True, text=True).stdout.split()
    ok = False
    for pid in out:
      try:
        os.kill(int(pid), sig)
        ok = True
      except (OSError, ValueError):
        pass
    return ok

  def branch_state(self) -> dict:
    cur = _s(self.params.get("GitBranch"))
    tgt = _s(self.params.get("UpdaterTargetBranch")) or cur
    return {"current": cur, "target": tgt, "choices": [{"id": k, "name": v} for k, v in BRANCHES.items()]}

  def set_branch(self, branch: str) -> bool:
    """받을 판을 정하고 바로 받기 시작한다. 실제로 바뀌는 건 다 받은 뒤 재부팅할 때."""
    if branch not in BRANCHES:
      raise ValueError("고를 수 없는 판이에요.")
    self.params.put("UpdaterTargetBranch", branch)
    return self.check_update(download=True)

  def reboot(self):
    self.params.put_bool("DoReboot", True)

  def reset_calibration(self):
    """설정 화면의 '캘리브레이션 초기화'와 같음. 켜져 있으면 주행 프로그램을 다시 띄워 바로 새로 맞추기 시작."""
    for k in ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay"):
      self.params.remove(k)
    if self.is_onroad():
      self.params.put_bool("OnroadCycleRequested", True)
