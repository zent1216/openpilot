"""검증·승인 시스템.

- 처음 후보는 사람이 승인해야 기준(approved)이 된다.
- 이후 후보는 기준과 항목별로 비교한다: 모든 항목이 허용 폭 이내면 자동 승인(기준 갱신),
  하나라도 허용 폭을 넘거나, 기준에 없던 새 항목이 생기면 '승인 대기'로 남기고 사람이 승인/거절한다.
- 승인된 값만 콤마4로 전달된다 (profile.json). 이전 승인본으로 되돌릴 수 있다.
"""
import json
import os
import time

from .analyze import flatten, tol_of

STATE = os.environ.get("LEARN_DIR", "/work/learn")


def _p(*a):
  p = os.path.join(STATE, *a)
  os.makedirs(os.path.dirname(p), exist_ok=True)
  return p


def _read(path, default):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def _write(path, obj):
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(obj, f, ensure_ascii=False, indent=1)
  os.replace(tmp, path)


def approved() -> dict | None:
  return _read(_p("approved.json"), None)


def diff(candidate: dict, base: dict | None) -> dict:
  """항목별 비교. new: 기준에 없던 항목, over: 허용 폭 초과, ok: 허용 폭 이내."""
  c = flatten(candidate)
  b = flatten(base) if base else {}
  res = {"new": {}, "over": {}, "ok": {}}
  for k, v in c.items():
    if k not in b:
      res["new"][k] = {"to": round(v, 4)}
    elif abs(v - b[k]) > tol_of(k):
      res["over"][k] = {"from": round(b[k], 4), "to": round(v, 4), "tol": tol_of(k)}
    else:
      res["ok"][k] = {"from": round(b[k], 4), "to": round(v, 4)}
  return res


def submit(candidate: dict, note: str = "") -> dict:
  """후보 제출 → 자동 승인되면 기준 갱신, 아니면 대기."""
  base = approved()
  d = diff(candidate, base["profile"] if base else None)
  cid = time.strftime("%Y%m%d-%H%M%S")
  rec = {"id": cid, "profile": candidate, "diff": d, "note": note, "created": int(time.time())}
  if base is not None and not d["new"] and not d["over"] and d["ok"]:
    _promote(rec, by="auto")
    rec["status"] = "auto_approved"
  else:
    rec["status"] = "pending"
    rec["reason"] = ("처음 학습 결과라 기준이 필요해요" if base is None
                     else "기준을 넘거나 새로 생긴 항목이 있어요")
    _write(_p("pending", f"{cid}.json"), rec)
  _write(_p("history", f"{cid}.json"), rec)
  return rec


def _promote(rec: dict, by: str):
  cur = approved()
  if cur:
    _write(_p("history", f"approved-{cur['id']}.json"), cur)
  new = {"id": rec["id"], "profile": rec["profile"], "approved_by": by, "approved_at": int(time.time())}
  _write(_p("approved.json"), new)
  _write(_p("profile.json"), export(new))


def export(app: dict) -> dict:
  """콤마4가 받을 형식: 승인된 값만, 짧게."""
  return {"version": 1, "id": app["id"], "values": {k: round(v, 4) for k, v in flatten(app["profile"]).items()}}


def pending() -> list[dict]:
  d = _p("pending", "x")[:-1]
  return [_read(os.path.join(d, f), {}) for f in sorted(os.listdir(d))] if os.path.isdir(d) else []


def approve(cid: str) -> dict:
  p = _p("pending", f"{cid}.json")
  rec = _read(p, None)
  if rec is None:
    raise KeyError(f"대기 중인 후보가 없어요: {cid}")
  _promote(rec, by="user")
  os.remove(p)
  return {"ok": True, "id": cid}


def reject(cid: str) -> dict:
  p = _p("pending", f"{cid}.json")
  if not os.path.exists(p):
    raise KeyError(f"대기 중인 후보가 없어요: {cid}")
  os.remove(p)
  return {"ok": True, "id": cid}


def rollback() -> dict:
  """직전 승인본으로 되돌린다."""
  d = _p("history", "x")[:-1]
  olds = sorted(f for f in os.listdir(d) if f.startswith("approved-")) if os.path.isdir(d) else []
  if not olds:
    raise KeyError("되돌릴 이전 승인본이 없어요")
  prev = _read(os.path.join(d, olds[-1]), None)
  os.remove(os.path.join(d, olds[-1]))
  _write(_p("approved.json"), prev)
  _write(_p("profile.json"), export(prev))
  return {"ok": True, "id": prev["id"]}
