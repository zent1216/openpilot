"""NAS 학습 서비스의 HTTP 입구 (커넥터 서버에 얹어서 같은 포트로 동작).

주소는 모두 비밀 토큰이 앞에 붙는다 (토큰 3종은 커넥터 비밀 문자열에서 만든다: ingest / read / admin).
- POST /ingest/<ingest>/<route>      콤마4가 쉐도잉 기록을 올림 (최대 40MB) → 분석해서 후보 제출
- GET  /profile/<read>               콤마4·앱이 승인된 프로필을 받음
- GET  /admin/<admin>/status         승인 상태와 대기 목록(차이 포함)
- POST /admin/<admin>/approve/<id>   승인 / reject/<id> 거절 / rollback 되돌리기
"""
import hashlib
import hmac
import json
import os
import re
import threading

from . import approval
from .analyze import analyze, load

MAX_BODY = 40 * 1024 * 1024
ROUTE_RE = re.compile(r"^[A-Za-z0-9_-]{4,64}$")
_lock = threading.Lock()


def tokens(secret: str) -> dict[str, str]:
  def t(name):
    return hmac.new(secret.encode(), name.encode(), hashlib.sha256).hexdigest()[:32]
  return {"ingest": t("ingest"), "read": t("read"), "admin": t("admin")}


def _shadow_dir() -> str:
  d = os.path.join(approval.STATE, "shadow")
  os.makedirs(d, exist_ok=True)
  return d


def ingest(route: str, body: bytes) -> dict:
  if not ROUTE_RE.match(route):
    raise ValueError("route 이름이 이상해요")
  if not body or len(body) > MAX_BODY:
    raise ValueError("본문 크기가 이상해요")
  with _lock:
    path = os.path.join(_shadow_dir(), f"{route}.jsonl")
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
      f.write(body)
    try:
      load(tmp)  # 형식 확인 (헤더와 줄 길이)
    except Exception as e:
      os.remove(tmp)
      raise ValueError(f"기록 형식이 맞지 않아요: {e}")
    os.replace(tmp, path)
    files = sorted(os.path.join(_shadow_dir(), f) for f in os.listdir(_shadow_dir()) if f.endswith(".jsonl"))
    prof = analyze([load(f) for f in files])
    rec = approval.submit(prof, note=f"{len(files)}개 기록 (방금: {route})")
  return {"id": rec["id"], "status": rec["status"], "files": len(files), "manual_rows": prof["manual_rows"]}


def profile() -> dict:
  p = os.path.join(approval.STATE, "profile.json")
  try:
    with open(p) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {"version": 1, "id": None, "values": {}}


def status() -> dict:
  a = approval.approved()
  return {"approved": {"id": a["id"], "by": a["approved_by"], "at": a["approved_at"]} if a else None,
          "pending": [{"id": r["id"], "reason": r.get("reason"), "diff": r["diff"], "note": r.get("note", "")} for r in approval.pending()]}


def register(mcp, secret: str) -> None:
  """FastMCP 서버에 HTTP 경로를 붙인다."""
  from starlette.responses import JSONResponse

  tk = tokens(secret)

  def ok(x, code=200):
    return JSONResponse(x, status_code=code)

  def guard(req, kind):
    if not hmac.compare_digest(req.path_params.get("tok", ""), tk[kind]):
      return ok({"error": "not found"}, 404)

  @mcp.custom_route("/ingest/{tok}/{route}", methods=["POST"])
  async def _ingest(req):
    if (g := guard(req, "ingest")):
      return g
    try:
      return ok(ingest(req.path_params["route"], await req.body()))
    except ValueError as e:
      return ok({"error": str(e)}, 400)

  @mcp.custom_route("/profile/{tok}", methods=["GET"])
  async def _profile(req):
    return guard(req, "read") or ok(profile())

  @mcp.custom_route("/admin/{tok}/status", methods=["GET"])
  async def _status(req):
    return guard(req, "admin") or ok(status())

  @mcp.custom_route("/admin/{tok}/{action}", methods=["POST"])
  async def _act(req):
    if (g := guard(req, "admin")):
      return g
    act = req.path_params["action"]
    try:
      if act == "rollback":
        return ok(approval.rollback())
      if act in ("approve", "reject"):
        body = await req.json()
        return ok(getattr(approval, act)(str(body.get("id", ""))))
    except KeyError as e:
      return ok({"error": str(e)}, 404)
    return ok({"error": "unknown action"}, 404)
