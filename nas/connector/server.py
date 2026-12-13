"""NAS 커넥터: claude.ai 에서 NAS 작업 폴더의 파일을 읽고 쓰고, 정해 둔 명령을 실행하게 해 주는 작은 MCP 서버.

보안 (꼭 지킬 것)
- 주소 맨 앞에 비밀 경로(NAS_SECRET)가 붙어서, 그걸 아는 사람만 들어올 수 있다. 길고 무작위로 만들고 남에게 보여 주지 않는다.
- 파일 읽기·쓰기는 NAS_ROOT 폴더 안으로만 된다 (밖으로 나가는 경로는 거부).
- 명령 실행은 NAS_ROOT 안에서 시간 제한을 두고 돌린다. 도커 컨테이너 안에서만 돌리고, 컨테이너에는 NAS_ROOT 외 폴더를 연결하지 않는다.
"""
import os
import subprocess
from pathlib import Path

from mcp.server.fastmcp import FastMCP

ROOT = Path(os.environ.get("NAS_ROOT", "/work")).resolve()
SECRET = os.environ.get("NAS_SECRET", "")
MAX_READ = 200_000
MAX_OUT = 20_000

if len(SECRET) < 24:
  raise SystemExit("NAS_SECRET 이 없거나 너무 짧아요 (24자 이상 무작위 문자열을 쓰세요)")

mcp = FastMCP("nas", streamable_http_path=f"/{SECRET}/mcp", host="0.0.0.0", port=int(os.environ.get("PORT", "8765")))


def _safe(p: str) -> Path:
  q = (ROOT / p).resolve()
  if q != ROOT and ROOT not in q.parents:
    raise ValueError("작업 폴더 밖은 안 돼요")
  return q


@mcp.tool()
def list_dir(path: str = ".") -> str:
  """작업 폴더 안의 폴더 내용을 보여 준다."""
  d = _safe(path)
  return "\n".join(f"{'d' if e.is_dir() else '-'} {e.stat().st_size:>12} {e.name}" for e in sorted(d.iterdir()))


@mcp.tool()
def read_file(path: str, offset: int = 0) -> str:
  """텍스트 파일을 읽는다 (최대 20만 자, offset 으로 이어 읽기)."""
  t = _safe(path).read_text(errors="replace")
  return t[offset:offset + MAX_READ] + ("\n…(이어서 읽으려면 offset 사용)" if len(t) > offset + MAX_READ else "")


@mcp.tool()
def write_file(path: str, content: str) -> str:
  """텍스트 파일을 쓴다 (폴더는 자동으로 만든다)."""
  f = _safe(path)
  f.parent.mkdir(parents=True, exist_ok=True)
  f.write_text(content)
  return f"{len(content)}자 저장: {path}"


@mcp.tool()
def run(command: str, timeout: int = 120) -> str:
  """작업 폴더에서 셸 명령을 실행한다 (기본 120초, 최대 1800초)."""
  r = subprocess.run(command, shell=True, cwd=ROOT, capture_output=True, text=True, timeout=min(max(timeout, 1), 1800))
  out = (r.stdout + r.stderr)[-MAX_OUT:]
  return f"exit {r.returncode}\n{out}"


@mcp.tool()
def restart() -> str:
  """서버를 다시 시작한다 (도커가 자동으로 다시 띄움). 코드를 새로 받은 뒤에 쓴다."""
  import threading
  threading.Timer(1.0, lambda: os._exit(0)).start()
  return "1초 뒤 다시 시작해요"


# 학습 서비스(쉐도잉 수신·프로필·승인) — /work/src/nas 에 받아 둔 코드를 쓴다. 없으면 건너뜀
try:
  import sys
  sys.path.insert(0, str(ROOT / "src" / "nas"))
  os.environ.setdefault("LEARN_DIR", str(ROOT / "learn"))
  from learn import http as learn_http
  learn_http.register(mcp, SECRET)
except Exception as _e:  # noqa: BLE001
  print("학습 서비스를 못 켰어요:", _e)

if __name__ == "__main__":
  mcp.run(transport="streamable-http")
