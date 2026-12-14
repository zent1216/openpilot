"""준파일럿: 콤마4의 와이파이(핫스팟) 연결이 언제 왜 끊기는지 기록한다.

- 2초마다 와이파이 상태(연결 여부·이름·신호 세기·주소·게이트웨이 응답)를 읽고, 바뀔 때만 한 줄씩 남긴다.
- 연결 중에는 30초마다 신호 세기를 한 줄 남겨서 끊기기 전에 신호가 약해졌는지 볼 수 있다.
- 읽기만 한다. 와이파이 설정을 바꾸거나 주행 제어에 끼어들지 않는다 (관리 서버 프로세스의 작은 스레드).
- 기록은 최근 3000줄만 남긴다.
"""
import json
import os
import re
import subprocess
import threading
import time

from openpilot.junpilot import store

LOG = "netlog.jsonl"
KEEP = 3000
POLL = 2.0
SIGNAL_EVERY = 30.0
PING_EVERY = 10.0


def _run(args: list[str], timeout: float = 2.0) -> str:
  try:
    return subprocess.run(args, capture_output=True, text=True, timeout=timeout).stdout
  except Exception:
    return ""


def _wifi_iface() -> str:
  try:
    for n in sorted(os.listdir("/sys/class/net")):
      if os.path.isdir(f"/sys/class/net/{n}/wireless") or n.startswith("wlan"):
        return n
  except OSError:
    pass
  return ""


def _read(path: str) -> str:
  try:
    with open(path) as f:
      return f.read().strip()
  except OSError:
    return ""


def parse_link(text: str) -> dict:
  """`iw dev <if> link` 출력에서 이름·신호·주파수를 뽑는다."""
  out = {}
  m = re.search(r"SSID:\s*(.+)", text)
  if m:
    out["ssid"] = m.group(1).strip()
  m = re.search(r"signal:\s*(-?\d+)", text)
  if m:
    out["signal"] = int(m.group(1))
  m = re.search(r"freq:\s*(\d+)", text)
  if m:
    out["freq"] = int(m.group(1))
  return out


def read_state(iface: str, ping: bool) -> dict:
  st = {"iface": iface, "oper": _read(f"/sys/class/net/{iface}/operstate")}
  st.update(parse_link(_run(["iw", "dev", iface, "link"])))
  m = re.search(r"inet (\d+\.\d+\.\d+\.\d+)", _run(["ip", "-4", "-o", "addr", "show", iface]))
  st["ip"] = m.group(1) if m else ""
  if ping and st["ip"]:
    gw = re.search(r"default via (\d+\.\d+\.\d+\.\d+)", _run(["ip", "-4", "route", "show", "dev", iface]))
    if gw:
      out = _run(["ping", "-c", "1", "-W", "1", gw.group(1)])
      st["gw_ok"] = "1 received" in out or " 0% packet loss" in out
  return st


def key_of(st: dict) -> tuple:
  """이게 바뀌면 사건으로 기록한다 (신호 세기는 제외)."""
  return (st.get("oper"), st.get("ssid", ""), st.get("ip", ""), st.get("freq", 0), st.get("gw_ok", True))


def append(entry: dict) -> None:
  path = os.path.join(store.data_dir(), LOG)
  lines = []
  try:
    with open(path) as f:
      lines = f.read().splitlines()
  except OSError:
    pass
  lines.append(json.dumps(entry, ensure_ascii=False))
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write("\n".join(lines[-KEEP:]) + "\n")
  os.replace(tmp, path)


def recent(n: int = 200) -> list[dict]:
  try:
    with open(os.path.join(store.data_dir(), LOG)) as f:
      lines = f.read().splitlines()[-n:]
  except OSError:
    return []
  out = []
  for ln in lines:
    try:
      out.append(json.loads(ln))
    except ValueError:
      continue
  return out


def summarize(entries: list[dict]) -> dict:
  """끊긴 횟수와 마지막으로 끊긴 때 신호 세기를 요약한다."""
  drops = [e for e in entries if e.get("ev") == "change" and e.get("oper") not in (None, "up")]
  gw = [e for e in entries if e.get("ev") == "change" and e.get("gw_ok") is False]
  last = drops[-1] if drops else None
  return {"drops": len(drops), "gw_fails": len(gw),
          "last_drop": last.get("t") if last else 0, "last_drop_signal": last.get("prev_signal") if last else None}


def watch(stop: threading.Event | None = None, read=read_state, now=time.time) -> None:
  iface = _wifi_iface()
  if not iface:
    return
  append({"t": int(now()), "ev": "start", "iface": iface})
  prev_key, prev_sig = None, None
  last_sig_t = last_ping_t = 0.0
  while not (stop and stop.is_set()):
    try:
      t = now()
      do_ping = t - last_ping_t >= PING_EVERY
      st = read(iface, do_ping)
      if do_ping:
        last_ping_t = t
      else:
        st["gw_ok"] = (prev_key[4] if prev_key else True)
      k = key_of(st)
      if k != prev_key:
        append({"t": int(t), "ev": "change", "prev_signal": prev_sig, **st})
        prev_key = k
        last_sig_t = t
      elif st.get("oper") == "up" and t - last_sig_t >= SIGNAL_EVERY:
        append({"t": int(t), "ev": "signal", "signal": st.get("signal"), "ssid": st.get("ssid", "")})
        last_sig_t = t
      if st.get("signal") is not None:
        prev_sig = st["signal"]
    except Exception:
      pass
    time.sleep(POLL)


def start() -> None:
  threading.Thread(target=watch, daemon=True, name="net_watch").start()
