"""준파일럿: 쉐도잉 기록을 내 NAS 학습 서버로 보낸다.

- NAS 주소(ingest 주소)는 관리 페이지에서 한 번 입력하면 이 기기에만 저장된다 (코드·로그·상태 화면에는 주소를 드러내지 않음).
- 주행 중에는 안 보낸다. 기록 파일이 2분 넘게 안 바뀌었을 때(주행이 끝났을 때) 한 번 보내고, 바뀌면 다시 보낸다.
- 이상 상황 목록('지금 이상해요' 포함)과 그때의 준파일럿 설정·학습값도 NOTES 이름으로 같이 보낸다 (12/30).
  서버를 바꾸지 않도록 쉐도잉 기록과 같은 형식의 머리말에 싣고 주행 줄은 비워 둔다.
- 실패하면 나중에 다시 시도한다. 주행 제어와는 완전히 별개 프로세스(관리 서버)에서 돈다.
"""
import hashlib
import json
import os
import threading
import time
import urllib.error
import urllib.request
from urllib.parse import urlparse

from openpilot.junpilot import shadow_log, store

CONFIG = "nas.json"
STATE = "nas_state.json"
IDLE_SECONDS = 120.0
RETRY_SECONDS = 300.0
NOTES = "issues"      # NAS 에 issues.jsonl 로 쌓임 (매번 최근 7일치로 덮어씀)


def get_config() -> dict:
  return store.load(CONFIG, {})


def set_config(ingest_url: str) -> None:
  u = urlparse(ingest_url.strip())
  if u.scheme not in ("https", "http") or not u.netloc or "/ingest/" not in u.path:
    raise ValueError("NAS 업로드(ingest) 주소를 그대로 붙여 넣어 주세요 (…/ingest/…)")
  store.save(CONFIG, {"url": ingest_url.strip().rstrip("/")})


def clear_config() -> None:
  store.save(CONFIG, {})


def public_status() -> dict:
  cfg = get_config()
  st = store.load(STATE, {})
  host = urlparse(cfg["url"]).netloc if cfg.get("url") else ""
  return {"configured": bool(cfg.get("url")), "host": host, "last_ok": st.get("last_ok", 0), "last_error": st.get("last_error", ""),
          "sent": len(st.get("sent", {}))}


def _post(url: str, body: bytes, timeout: float = 60) -> dict:
  req = urllib.request.Request(url, data=body, method="POST", headers={"Content-Type": "application/octet-stream"})
  with urllib.request.urlopen(req, timeout=timeout) as r:
    return json.loads(r.read() or b"{}")


def notes_body(version: str = "") -> bytes | None:
  """이상 상황 목록 + 설정 + 차로 가운데 학습값. 목록이 비어 있으면 None."""
  from openpilot.junpilot.issues import IssueLog
  log = IssueLog()
  if not log.items:
    return None
  head = {"v": shadow_log.VERSION, "fields": shadow_log.FIELDS, "period": shadow_log.PERIOD, "version": version,
          "text": log.text(None, version).split("\n"), "issues": log.items,
          "settings": {k: v for k, v in store.get_settings().items() if isinstance(v, (bool, int, float))},
          "lane_learn": store.load("lane_learn.json", {}), "lane_center": store.load("lane_center.json", {})}
  return (json.dumps(head, ensure_ascii=False, separators=(",", ":")) + "\n").encode()


def _version() -> str:
  try:
    from openpilot.common.params import Params
    p = Params()
    branch, commit = (v.decode() if isinstance(v, bytes) else str(v or "") for v in (p.get("GitBranch"), p.get("GitCommit")))
    return f"{branch} {commit[:7]}"
  except Exception:
    return ""


def _sync_notes(cfg: dict, st: dict, now: float, post) -> int:
  """이상 상황 목록이 2분 넘게 안 바뀌었고 지난번과 내용이 다르면 보낸다."""
  p = os.path.join(store.data_dir(), "issues.json")
  if not os.path.exists(p) or now - os.path.getmtime(p) < IDLE_SECONDS:
    return 0
  body = notes_body(_version())
  if body is None:
    return 0
  digest = hashlib.sha256(body).hexdigest()
  if st.get("notes") == digest:
    return 0
  post(f"{cfg['url']}/{NOTES}", body)
  st["notes"] = digest
  return 1


def sync_once(now: float | None = None, post=_post) -> int:
  """보낼 게 있으면 보내고, 보낸 파일 수를 돌려준다. 설정이 없으면 0."""
  cfg = get_config()
  if not cfg.get("url"):
    return 0
  now = time.time() if now is None else now
  st = store.load(STATE, {})
  sent = st.setdefault("sent", {})
  d = shadow_log.shadow_dir()
  n = 0
  for f in sorted(os.listdir(d)):
    if not f.endswith(".jsonl"):
      continue
    p = os.path.join(d, f)
    mt, size = os.path.getmtime(p), os.path.getsize(p)
    route = f[:-6]
    if now - mt < IDLE_SECONDS or size < 200:
      continue
    if sent.get(route) == [int(mt), size]:
      continue
    try:
      with open(p, "rb") as fh:
        post(f"{cfg['url']}/{route}", fh.read())
      sent[route] = [int(mt), size]
      st["last_ok"] = int(now)
      st["last_error"] = ""
      n += 1
    except (urllib.error.URLError, OSError, ValueError) as e:
      st["last_error"] = f"{type(e).__name__}"  # 주소·토큰이 담길 수 있는 메시지는 남기지 않음
      break
  else:
    try:
      if _sync_notes(cfg, st, now, post):
        st["last_ok"] = int(now)
        st["last_error"] = ""
        n += 1
    except Exception as e:   # 이 목록 때문에 주행 기록 보내기가 막히지 않게
      st["last_error"] = f"{type(e).__name__}"
  store.save(STATE, st)
  return n


def start(interval: float = RETRY_SECONDS) -> threading.Thread:
  def loop():
    while True:
      try:
        sync_once()
      except Exception:
        pass
      time.sleep(interval)
  t = threading.Thread(target=loop, daemon=True, name="nas-sync")
  t.start()
  return t
