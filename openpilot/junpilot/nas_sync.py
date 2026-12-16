"""준파일럿: 쉐도잉 기록을 내 NAS 학습 서버로 보낸다.

- NAS 주소(ingest 주소)는 관리 페이지에서 한 번 입력하면 이 기기에만 저장된다 (코드·로그·상태 화면에는 주소를 드러내지 않음).
- 주행 중에는 안 보낸다. 기록 파일이 2분 넘게 안 바뀌었을 때(주행이 끝났을 때) 한 번 보내고, 바뀌면 다시 보낸다.
- 실패하면 나중에 다시 시도한다. 주행 제어와는 완전히 별개 프로세스(관리 서버)에서 돈다.
"""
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
