import hashlib
import json
import time
from pathlib import Path

import pytest

from openpilot.junpilot import ai_archive as archive, ai_transfer as tx
from openpilot.junpilot.tests.test_server import env, paired  # noqa: F401

ROUTE = "0000001c--4e7a1b2c3d"


def recording(dev):
  dev.root = Path(dev.root)
  dev.onroad = True
  dev.params["CurrentRoute"] = ROUTE.encode()
  for n in [0,1]:
    segment(dev,n)


def segment(dev,n):
  d = dev.root / f"{ROUTE}--{n}"
  d.mkdir(exist_ok=True)
  for name in (*archive.ROAD, "dcamera.hevc", "driver.mp4"):
    (d / name).write_bytes(f"{n}-{name}".encode())
  return d


def test_event_pins_both_cameras_and_next_segment(env):
  app, dev, _ = env
  recording(dev)
  app.mark_issue()
  folder = archive.root() / ROUTE
  archive.preserve(dev, folder)
  segment(dev,2)
  segment(dev,3)
  archive.preserve(dev, folder)
  archive.preserve(dev, folder)
  assert len(list((folder/"road").iterdir())) == 9
  path = dev.root / (ROUTE+"--1") / "fcamera.hevc"
  with path.open("ab") as f:
    f.write(b"tail")
  path.unlink()
  dev.onroad = False
  items = list(tx.plan(dev,folder))
  assert not any("dcamera" in k or "driver" in k or "00003_" in k for k,*_ in items)
  assert next(p for k,p,*_ in items if k=="00001_fcamera.hevc").read_bytes().endswith(b"tail")
  assert json.loads(items[-1][1])["missing"] == []


def test_selected_phone_retries_and_does_not_use_google(env,monkeypatch):
  app,dev,base = env
  s = paired(app,base)
  url = base + "/api/ai-log"
  assert s.post(url,json={"mode":"phone","phone":"S25"}).json()["mine"]
  app.new_code()
  other = paired(app,base)
  assert not other.get(url).json()["mine"]
  assert other.post(url+"/next",json={}).status_code == 403
  monkeypatch.setattr(tx.gdrive,"connected",lambda:pytest.fail("phone mode must stay local"))
  recording(dev)
  app.issues.add("line_cross",10,{})
  archive.preserve(dev,archive.root()/ROUTE)
  assert not app.transfer.direct()
  assert s.post(url,json={"mode":"off"}).status_code == 403
  assert "X-Junpilot-Piece" not in s.post(url+"/next",json={}).headers
  dev.onroad=False
  app.transfer.off_since=time.monotonic()-31
  first=s.post(url+"/next",json={})
  key=first.headers["X-Junpilot-Piece"]
  assert s.post(url+"/next",json={}).headers["X-Junpilot-Piece"]==key
  assert s.post(url+"/ack",json={"key":"wrong"}).status_code==400
  assert other.post(url+"/ack",json={"key":key}).status_code==403
  names=[]
  for _ in range(20):
    r=s.post(url+"/next",json={})
    k=r.headers.get("X-Junpilot-Piece")
    if not k:
      break
    route,name,sha=k.split("/")
    assert route==ROUTE and hashlib.sha256(r.content).hexdigest()==sha
    names.append(name)
    assert s.post(url+"/ack",json={"key":k}).status_code==200
  assert names[-1]=="complete.json" and len(names)==8
  assert not list((archive.root()/ROUTE/"road").iterdir())
  assert (dev.root/(ROUTE+"--0")/"fcamera.hevc").exists()
  assert tx.Transfer(dev).next_piece() is None


def test_direct_wifi_and_remote_verification(env,monkeypatch):
  app,dev,_=env
  t=app.transfer
  monkeypatch.setattr(tx.gdrive,"connected",lambda:True)
  t.configure("test",{"mode":"direct","ssid":"home"})
  monkeypatch.setattr(tx,"wifi",lambda s:False)
  t.off_since=time.monotonic()-45
  assert not t.direct()
  monkeypatch.setattr(tx,"wifi",lambda s:s=="home")
  monkeypatch.setattr(tx.gdrive,"folder",lambda *args:{"id":"f"})
  folder=archive.root()/ROUTE
  folder.mkdir()
  (folder/"123.jpa").write_bytes(b"0123456789")
  monkeypatch.setattr(tx,"CHUNK",4)
  replies=iter([False,False,True])
  monkeypatch.setattr(tx,"verified",lambda *args:next(replies))
  uploads=[]
  monkeypatch.setattr(tx.gdrive,"upload",lambda *args:uploads.append(args))
  with pytest.raises(RuntimeError):
    t.direct()
  assert t.sent==0 and t.direct() and t.sent==1
  assert len(uploads)==1 and uploads[0][-1]==[b"0123"]
  assert t.next_piece()[1]==b"4567"


def test_locked_or_missing_original(env):
  app,dev,_=env
  recording(dev)
  app.issues.add("hard_brake",5,{})
  folder=archive.root()/ROUTE
  lock=dev.root/(ROUTE+"--1")/"rlog.lock"
  lock.touch()
  with pytest.raises(RuntimeError):
    list(tx.plan(dev,folder))
  lock.unlink()
  manifest=json.loads(list(tx.plan(dev,folder))[-1][1])
  assert "00002_ecamera.hevc" in manifest["missing"]
