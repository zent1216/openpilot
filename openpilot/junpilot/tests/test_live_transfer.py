import hashlib
import json
from pathlib import Path
import pytest
from openpilot.junpilot import ai_archive as arc, live_transfer as live, ai_transfer as tx
from openpilot.junpilot.tests.test_server import env, paired  # noqa: F401
from openpilot.junpilot.tests.test_ai_transfer import ROUTE, recording, segment


def test_transfer_health():
  from types import SimpleNamespace as NS
  from openpilot.junpilot.collector import live_transfer_healthy
  class SM(dict):
    alive = {"deviceState": True, "modelV2": True}
    valid = {"modelV2": True}
  sm = SM(deviceState=NS(thermalStatus=NS(raw=1)), modelV2=NS(frameDropPerc=0))
  assert live_transfer_healthy(sm)
  sm["modelV2"].frameDropPerc = 2
  assert not live_transfer_healthy(sm)
  sm["modelV2"].frameDropPerc = 0
  sm["deviceState"].thermalStatus.raw = 2
  assert not live_transfer_healthy(sm)
  assert not live_transfer_healthy({})


def test_disconnect_reboot_tail_and_drive_manifest(env,monkeypatch):
  app,dev,base=env
  api=base+"/api/ai-log"
  client=paired(app,base)
  assert client.post(api,json={"mode":"phone","protocol":2}).json()["live"]
  monkeypatch.setattr(live,"BLOCK",8)
  monkeypatch.setattr(live,"LOG_BLOCK",4)
  recording(dev)
  path=dev.root/f"{ROUTE}--1"/"fcamera.hevc"
  path.write_bytes(b"0123456789")
  app.transfer.archive.mark("mark")
  folder=arc.root()/ROUTE
  arc.preserve(dev,folder)
  jpa=folder/"123.jpa"
  jpa.write_bytes(b"ABCDEF")
  app.transfer.archive.path=jpa
  def take(version=2):
    response=client.post(api+"/next",json={"protocol":version})
    assert response.ok
    return response.headers.get("X-Junpilot-Piece"),response.content
  def ack(k):
    return client.post(api+"/ack",json={"protocol":2,"key":k})
  assert not take()[0]
  app.transfer.healthy=lambda:True
  assert not take(1)[0]
  first=take()
  assert first[1]==b"ABCD"
  assert take()==first
  assert ack(first[0]).ok
  lost=take()
  app.transfer=tx.Transfer(dev)
  app.transfer.healthy=lambda:True
  assert take()==lost
  items={first[0].split("/")[1]:first[1]}
  def drain():
    for _ in range(100):
      key,data=take()
      if not key:
        return
      _,name,sha=key.split("/")
      assert hashlib.sha256(data).hexdigest()==sha
      assert name not in items
      items[name]=data
      assert ack(key).ok
    pytest.fail("no end")
  drain()
  assert "complete.json" not in items
  assert "00001_fcamera.hevc.jp000000" in items
  assert "00001_fcamera.hevc.seal" not in items
  with path.open("ab") as f:
    f.write(b"end")
  segment(dev,2)
  arc.preserve(dev,folder)
  drain()
  assert "00001_fcamera.hevc.seal" in items
  dev.onroad=False
  drain()
  manifest=json.loads(items["complete.json"])
  assert manifest["missing"]==[]
  for name,info in manifest["parts"].items():
    data=b""
    for i,digest in enumerate(json.loads(items[name+".seal"])["sha256"]):
      part=items[f"{name}.jp{i:06d}"]
      assert hashlib.sha256(part).hexdigest()==digest
      data+=part
    assert len(data)==info["size"]
    if name=="00001_fcamera.hevc":
      assert data==path.read_bytes()==b"0123456789end"
    assert "dcamera" not in name
  assert not list((folder/"road").iterdir())
  assert app.transfer.next_piece() is None


def test_adaptive_video_budget():
  from types import SimpleNamespace as NS
  from openpilot.junpilot.collector import live_video_rate, VideoBudget
  class SM(dict):
    alive = valid = {"deviceState": True, "modelV2": True}
  dev = NS(thermalStatus=NS(raw=0), cpuTempC=[65], gpuTempC=[70])
  model = NS(frameDropPerc=0)
  sm = SM(deviceState=dev, modelV2=model)
  mib = 1024**2
  budget = VideoBudget()
  assert budget.update(live_video_rate(sm), 100) == 2*mib
  dev.gpuTempC = [75]
  assert budget.update(live_video_rate(sm), 101) == mib
  dev.maxTempC = 80
  assert budget.update(live_video_rate(sm), 102) == mib//2
  dev.maxTempC = 60
  dev.gpuTempC = [60]
  assert budget.update(live_video_rate(sm), 106) == mib//2
  assert budget.update(live_video_rate(sm), 107) == 2*mib
  for drop, limit in [(0.5, mib), (1, mib//2), (2, 0), (float("nan"), 0)]:
    model.frameDropPerc = drop
    assert live_video_rate(sm) == limit
  model.frameDropPerc = 0
  dev.thermalStatus.raw = 2
  assert live_video_rate(sm) == 0
  assert live_video_rate({}) == 0


def test_pacing_changes_within_a_piece():
  from openpilot.junpilot.web.server import send_video
  block = 64 * 1024
  elapsed = [0.]
  out = bytearray()
  def sleep(dt):
    elapsed[0] += dt
  def rate():
    return 2 * 1024**2 if len(out) < block else 512 * 1024
  data = b'x' * (3 * block + 9)
  assert send_video(out.extend, data, rate, lambda: elapsed[0], sleep)
  assert out == data
  assert elapsed[0] == pytest.approx(1/32 + (2*block + 9)/(512*1024))
  out.clear()
  assert not send_video(out.extend, data, lambda: 0 if out else rate(), lambda: elapsed[0], sleep)
  assert len(out) == block


def test_http_interrupted_video_retries_same_piece(env, monkeypatch):
  import requests
  from openpilot.junpilot.web import server
  app, dev, base = env
  client = paired(app, base)
  api = base + "/api/ai-log"
  assert client.post(api, json={"mode":"phone", "protocol":2}).ok
  recording(dev)
  data = b"x" * 131072
  (dev.root / f"{ROUTE}--0" / "fcamera.hevc").write_bytes(data)
  app.transfer.archive.mark("mark")
  app.transfer.healthy = lambda: True
  original = server.send_video
  def interrupt(write, body, rate):
    write(body[:65536])
    return False
  monkeypatch.setattr(server, "send_video", interrupt)
  with pytest.raises(requests.exceptions.ChunkedEncodingError):
    for _ in range(6):
      response = client.post(api+"/next", json={"protocol":2})
      key = response.headers["X-Junpilot-Piece"]
      assert client.post(api+"/ack", json={"protocol":2, "key":key}).ok
  pending = app.transfer.live_pending[0]
  monkeypatch.setattr(server, "send_video", original)
  app.transfer.healthy = lambda: False
  assert "X-Junpilot-Piece" not in client.post(api+"/next", json={"protocol":2}).headers
  app.transfer.healthy = lambda: True
  retry = client.post(api+"/next", json={"protocol":2})
  assert retry.headers["X-Junpilot-Piece"] == pending
  assert retry.content == data


def test_wrong_phone_and_locked_segment(env):
  app,dev,_=env
  t=app.transfer
  t.configure("first",{"mode":"phone","protocol":2})
  recording(dev)
  t.archive.mark("mark")
  lock=Path(dev.root)/f"{ROUTE}--1"/"rlog.lock"
  lock.touch()
  dev.onroad=False
  with pytest.raises(PermissionError):
    t.phone("other",protocol=2)
  for _ in range(20):
    piece=t.phone("first",protocol=2)
    if not piece:
      break
    key,_=piece
    assert "complete.json" not in key and "00001_fcamera.hevc" not in key
    t.phone("first",ack=key,protocol=2)
  assert not t.phone("first",protocol=2)
  lock.unlink()
  assert t.phone("first",protocol=2)
