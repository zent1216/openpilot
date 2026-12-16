"""준파일럿: 저화질 영상(qcamera.ts)용 자막(.srt) 만들기.

같은 구간의 요약 로그(qlog)에서 1초마다 시각·속도·크루즈 설정속도·오파 상태·끼어들기 감지를 뽑는다.
영상 파일과 이름이 같은 .srt라서(예: 017_qcamera.ts / 017_qcamera.srt) 영상 앱이 자동으로 자막을 띄운다.
"""
import datetime
import os

KST = datetime.timezone(datetime.timedelta(hours=9))


def _events(path: str):
  import zstandard as zstd
  from openpilot.cereal import log
  with open(path, "rb") as f:
    dat = f.read()
  if path.endswith(".zst"):
    dat = zstd.ZstdDecompressor().stream_reader(dat).read()
  return log.Event.read_multiple_bytes(dat)


def _fmt(sec: float) -> str:
  ms = int(round(sec * 1000))
  h, ms = divmod(ms, 3600_000)
  m, ms = divmod(ms, 60_000)
  s, ms = divmod(ms, 1000)
  return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"


def rows_from(events) -> list[dict]:
  """1초마다 한 줄: {t: 영상 기준 초, wall: 유닉스초 또는 None, v, set, cruise, lat, en, cut}"""
  # 유닉스초 - 모노초. 부팅 직후 initData 시각은 틀릴 때가 많아(시계 맞추기 전) GPS > clocks > initData 순으로 씀
  offs: dict[str, float] = {}
  t0 = None        # 영상 첫 프레임 (모노초)
  cur: dict = {"v": 0.0, "set": 0.0, "cruise": False, "lat": False, "en": False, "cut": 0.0, "long": False, "vcruise": 0.0}
  rows, next_t = [], None
  for e in events:
    w = e.which()
    mono = e.logMonoTime / 1e9
    if w == "initData" and e.initData.wallTimeNanos:
      offs.setdefault("init", e.initData.wallTimeNanos / 1e9 - mono)
    elif w == "clocks" and e.clocks.wallTimeNanos:
      offs.setdefault("clocks", e.clocks.wallTimeNanos / 1e9 - mono)
    elif w in ("gpsLocationExternal", "gpsLocation") and getattr(e, w).hasFix and getattr(e, w).unixTimestampMillis:
      offs.setdefault("gps", getattr(e, w).unixTimestampMillis / 1e3 - mono)
    elif w == "qRoadEncodeIdx" and t0 is None:
      t0 = mono
    elif w == "carState":
      c = e.carState
      # 롱컨이면 크루즈 설정속도는 vCruise, 켜짐은 carControl.longActive (cruiseState는 순정 크루즈용)
      cur.update(v=c.vEgo * 3.6, set=c.cruiseState.speedCluster * 3.6, cruise=c.cruiseState.enabled,
                 vcruise=c.vCruise if 0 < c.vCruise < 250 else 0.0, cut=getattr(c, "junpilotCutInSpeed", 0.0) * 3.6)
    elif w == "carControl":
      cur.update(lat=e.carControl.latActive, en=e.carControl.enabled, long=e.carControl.longActive)
    if w != "carState":
      continue
    if t0 is None:
      t0 = mono
    if next_t is None:
      next_t = t0
    while mono >= next_t:
      rows.append({**cur, "t": next_t - t0, "mono": next_t})
      next_t += 1.0
  off = offs.get("gps", offs.get("clocks", offs.get("init")))
  for r in rows:
    r["wall"] = r.pop("mono") + off if off is not None else None
  return rows


def line(r: dict) -> str:
  clock = datetime.datetime.fromtimestamp(r["wall"], KST).strftime("%H:%M:%S") if r["wall"] else "--:--:--"
  parts = [clock, f"{max(r['v'], 0.0):.0f}km/h"]
  if r.get("long") and r.get("vcruise", 0) > 0:
    parts.append(f"롱컨 {r['vcruise']:.0f}")
  else:
    parts.append(f"크루즈 {r['set']:.0f}" if r["cruise"] and r["set"] > 0 else "크루즈 꺼짐")
  parts.append("조향 중" if r["lat"] else ("오파 켜짐" if r["en"] else "오파 꺼짐"))
  if r["cut"] > 0:
    parts.append(f"끼어들기 {r['cut']:.0f}km/h")
  return " · ".join(parts)


def make_srt(rows: list[dict]) -> str:
  out = []
  for i, r in enumerate(rows, 1):
    out.append(f"{i}\n{_fmt(r['t'])} --> {_fmt(r['t'] + 1.0)}\n{line(r)}\n")
  return "\n".join(out)


def for_video(video_path: str, out_dir: str) -> str | None:
  """영상과 같은 폴더의 qlog로 자막을 만들어 파일 경로를 돌려준다. 못 만들면 None."""
  seg = os.path.dirname(video_path)
  for q in ("qlog.zst", "qlog"):
    qp = os.path.join(seg, q)
    if os.path.isfile(qp):
      break
  else:
    return None
  try:
    rows = rows_from(_events(qp))
  except Exception:
    return None
  if not rows:
    return None
  os.makedirs(out_dir, exist_ok=True)
  out = os.path.join(out_dir, os.path.basename(seg) + ".srt")
  with open(out, "w", encoding="utf-8") as f:
    f.write(make_srt(rows))
  return out
