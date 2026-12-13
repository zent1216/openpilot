import json

import pytest

pytest.importorskip("mcp")

from learn import approval  # noqa: E402
from learn import http as lh  # noqa: E402
from learn.tests.test_learn import make  # noqa: E402


def test_ingest_and_admin_flow(tmp_path, monkeypatch):
  from starlette.testclient import TestClient
  from mcp.server.fastmcp import FastMCP
  monkeypatch.setattr(approval, "STATE", str(tmp_path / "learn"))
  m = FastMCP("t")
  lh.register(m, "s" * 40)
  tk = lh.tokens("s" * 40)
  c = TestClient(m.streamable_http_app())
  p = tmp_path / "a.jsonl"; make(p)
  body = p.read_bytes()
  assert c.post("/ingest/wrong/abcd--1", content=body).status_code == 404
  assert c.post(f"/ingest/{tk['ingest']}/bad route", content=body).status_code in (400, 404)
  r = c.post(f"/ingest/{tk['ingest']}/000000c5--1", content=body)
  assert r.status_code == 200 and r.json()["status"] == "pending"
  assert c.get(f"/admin/{tk['admin']}/status").json()["pending"]
  assert c.get(f"/admin/{tk['read']}/status").status_code == 404      # 읽기 토큰으로는 관리 불가
  cid = r.json()["id"]
  assert c.post(f"/admin/{tk['admin']}/approve", json={"id": cid}).json()["ok"]
  prof = c.get(f"/profile/{tk['read']}").json()
  assert prof["id"] == cid and prof["values"]
  assert c.get(f"/profile/{tk['ingest']}").status_code == 404
  assert c.post(f"/ingest/{tk['ingest']}/x1y2z3--1", content=b"garbage").status_code == 400
