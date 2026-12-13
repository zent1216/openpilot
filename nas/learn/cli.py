"""NAS에서 쓰는 명령: python -m learn.cli <analyze|status|approve|reject|rollback> ..."""
import glob
import json
import sys

from . import approval
from .analyze import analyze, load


def main(argv):
  cmd = argv[0] if argv else "status"
  if cmd == "analyze":
    files = [f for pat in argv[1:] for f in glob.glob(pat)]
    if not files:
      print("shadow.jsonl 파일을 못 찾았어요"); return 1
    prof = analyze([load(f) for f in files])
    print(json.dumps({"rows": prof["rows"], "manual_rows": prof["manual_rows"],
                      "found": sorted(approval.flatten(prof))}, ensure_ascii=False))
    rec = approval.submit(prof, note=f"{len(files)}개 기록")
    print(json.dumps({"id": rec["id"], "status": rec["status"], "reason": rec.get("reason"), "diff": rec["diff"]}, ensure_ascii=False, indent=1))
  elif cmd == "status":
    a = approval.approved()
    print("승인된 기준:", a["id"] if a else "없음")
    for r in approval.pending():
      print("대기:", r["id"], r.get("reason"))
  elif cmd in ("approve", "reject"):
    print(getattr(approval, cmd)(argv[1]))
  elif cmd == "tokens":
    import os

    from .http import tokens
    host = argv[1] if len(argv) > 1 else "https://<NAS 주소>"
    t = tokens(os.environ["NAS_SECRET"])
    print(f"콤마4 업로드(ingest) : {host}/ingest/{t['ingest']}")
    print(f"프로필 받기(read)    : {host}/profile/{t['read']}")
    print(f"앱 승인(admin)       : {host}/admin/{t['admin']}")
  elif cmd == "rollback":
    print(approval.rollback())
  else:
    print(__doc__); return 1
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
