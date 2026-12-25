from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np

from openpilot.junpilot import ai_archive as arc, ai_record as ar, export_features as export


class SM(dict):
  logMonoTime = dict(carState=100, carControl=100, deviceMotion=100)
  valid = dict(carState=True, carControl=True, deviceMotion=True)


def packets(monkeypatch, tmp_path):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  sock = Mock()
  monkeypatch.setattr(ar.socket, "AF_UNIX", 1, raising=False)
  monkeypatch.setattr(ar.socket, "socket", lambda *_: sock)
  sender = ar.Sender()
  sock.setblocking.assert_called_once_with(False)
  model = NS(chestnut=False, jp_checkpoint=b"test-1.0",
             npy={k: np.zeros(n, np.float32) for k, n in (("desire", 8), ("traffic_convention", 2), ("action_t", 2))})
  out = dict(hidden_state=np.arange(512, dtype=np.float32), action=np.arange(4, dtype=np.float32))
  cs = NS(vEgo=12, aEgo=0, steeringAngleDeg=1, steeringTorque=2, steeringPressed=False, gasPressed=False,
          brakePressed=False, leftBlinker=False, rightBlinker=False, steeringRateDeg=0)
  cc = NS(latActive=True, longActive=False, actuators=NS(steeringAngleDeg=4, curvature=.003))
  msg = NS(timestampEof=100, meta=NS(laneChangeState=NS(raw=2)), action=NS(desiredCurvature=.002, desiredAcceleration=0),
           laneLines=[NS(y=[i]*9) for i in range(4)], laneLineProbs=[.9]*4, laneLineStds=[.1]*4)
  sm = SM(carState=cs, carControl=cc, modelV2=msg, controlsState=NS(curvature=0),
          deviceMotion=NS(angularVelocityDevice=NS(z=.08, valid=True)), vehicleParameters=NS(roll=0, angleOffsetDeg=1))
  cam = NS(frame_id=10, timestamp_eof=100)
  sender.send(1, cam, cam, model, out, sm, msg, True)
  sender.steering(sm, NS(get_steer_from_curvature=lambda k,v,r: -k), cc, .002, True)
  a,b = [call.args[0] for call in sock.sendto.call_args_list]
  sock.sendto.side_effect = BlockingIOError()
  sender.send(2, cam, cam, model, out, sm, msg, True)
  model.chestnut = True
  sender.send(3, cam, cam, model, out, sm, msg, True)
  assert sock.sendto.call_count == 3
  return a,b


def test_record_roundtrip(tmp_path, monkeypatch):
  a,b = packets(monkeypatch, tmp_path)
  dev = NS(is_onroad=lambda:True, get_param=lambda k:dict(CurrentRoute="route", Version="1.0",GitCommit="abc")[k])
  log = arc.Archive(dev)
  log.ingest(b, 1.)
  log.ingest(a, 1.01)
  h,r = export.read(log.path)
  assert h["openpilot"] == "1.0" and h["checkpoint"] == "test-1.0"
  assert r["matched"][0] and r["heightEnabled"][0] and r["steeringAfterDeg"][0] == 4
  assert np.isclose(r["steeringBeforeDeg"][0], np.degrees(.002)+1)
  assert np.array_equal(r["feature"][0], np.arange(512))
  assert r["laneChangeState"][0] == 2
  z = export.arrays(r)
  assert z["X"].shape == (1,16) and z["A"].shape == (1,6) and np.isclose(z["X"][0,7],.08)
  log.ingest(a, 2.)
  log.ingest(b"", 2.3)
  _,missing = export.read(log.path)
  assert missing["matched"][-1] == 0 and np.isnan(missing["steeringBeforeDeg"][-1])
  seq = np.repeat(r, 300)
  seq["sequence"] = np.arange(300)
  seq["sequence"][150:] += 1
  assert [len(x) for x in export.runs(seq)] == [150,150]
  with log.path.open("rb") as f:
    header = f.readline()
  for p in log.path.parent.glob("*.jpa"):
    p.write_bytes(header + seq.tobytes() if p == log.path else header)
  target = tmp_path / "export"
  export.export_route(log.path.parent, target, "A0")
  files = sorted(target.glob("g_*.npz"))
  assert len(files) == 2 and all(p.name[2:4] == "A0" for p in files)
  with np.load(files[0]) as z:
    assert z["F"].shape == (150,512)


def test_no_files_when_disabled(tmp_path, monkeypatch):
  a,b = packets(monkeypatch, tmp_path)
  arc.store.save(arc.CONFIG, {"record":False})
  log = arc.Archive(NS(is_onroad=lambda:True, get_param=lambda k:"abc"))
  log.ingest(a, 3.)
  log.ingest(b, 3.)
  assert log.path is None
