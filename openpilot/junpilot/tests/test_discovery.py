import hashlib
import hmac
import json
import socket
import threading
import time
from types import SimpleNamespace

import pytest
import requests

from openpilot.junpilot import discovery
from openpilot.junpilot.web.server import App
from test_server import env, paired

TOKEN = "c" * 64
NONCE = "b" * 32
IDENTITY = "a" * 32
PROOF = "d065ad2c34a53c1f9e7a3fee6f745205789a6f9c92bf9a7d866d1e8bf5e7ba28"


def test_cross_language_proof_and_no_token_disclosure():
  app = SimpleNamespace(device_id=IDENTITY, tokens=lambda: {TOKEN: {}})
  result = discovery.reply(app, NONCE, hashlib.sha256(TOKEN.encode()).hexdigest(), "10.192.201.159", 8082)
  assert result["proof"] == PROOF
  assert TOKEN not in json.dumps(result)
  assert result["host"] == "10.192.201.159"
  assert "proof" not in discovery.reply(app, NONCE, "", "10.192.201.159", 8082)


def test_malformed_discovery_query_is_rejected():
  app = SimpleNamespace(device_id=IDENTITY, tokens=lambda: {})
  for nonce, key in (("", ""), ("x" * 32, ""), (NONCE, "bad")):
    with pytest.raises(ValueError):
      discovery.reply(app, nonce, key, "10.1.1.1", 8082)


def test_actual_udp_search_reply():
  app = SimpleNamespace(device_id=IDENTITY, tokens=lambda: {TOKEN: {}})
  stop = threading.Event()
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
    reserve.bind(("127.0.0.1", 0))
    port = reserve.getsockname()[1]
  thread = threading.Thread(target=discovery.serve, args=(app, 8082, port, stop), daemon=True)
  thread.start()
  try:
    request = json.dumps({"service": "junpilot-discover", "nonce": NONCE,
                          "key_id": hashlib.sha256(TOKEN.encode()).hexdigest()}).encode()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
      client.settimeout(0.2)
      deadline = time.monotonic() + 3
      while time.monotonic() < deadline:
        client.sendto(request, ("127.0.0.1", port))
        try:
          packet, address = client.recvfrom(2048)
          break
        except socket.timeout:
          continue
      else:
        pytest.fail("UDP discovery did not reply")
    result = json.loads(packet)
    expected = hmac.new(TOKEN.encode(), (NONCE + "|" + IDENTITY + "|127.0.0.1|8082").encode(), hashlib.sha256).hexdigest()
    assert result["proof"] == expected
    assert address[0] == "127.0.0.1"
  finally:
    stop.set()
    thread.join(2)
    assert not thread.is_alive()


def test_identity_survives_restart(env):
  app, device, base = env
  assert App(device).device_id == app.device_id


def test_discovery_http_works_before_pairing(env):
  app, device, base = env
  result = requests.get(base + "/api/discovery", params={"nonce": NONCE}).json()
  assert result["service"] == "junpilot"
  assert result["id"] == app.device_id
  assert "proof" not in result
  assert requests.get(base + "/api/discovery", params={"nonce": "invalid"}).status_code == 400


def test_signed_http_discovery_preserves_existing_pairing(env):
  app, device, base = env
  session = paired(app, base)
  token = next(iter(app.tokens()))
  query = {"nonce": NONCE, "key_id": hashlib.sha256(token.encode()).hexdigest()}
  result = requests.get(base + "/api/discovery", params=query).json()
  expected = hmac.new(token.encode(),
    (NONCE + "|" + app.device_id + "|127.0.0.1|" + str(result["port"])).encode(), hashlib.sha256).hexdigest()
  assert result["proof"] == expected
  assert session.get(base + "/api/status").status_code == 200


def test_pairing_code_request_is_idempotent_and_works_parked(env):
  app, device, base = env
  first = requests.post(base + "/api/show_code", json={}).json()
  second = requests.post(base + "/api/show_code", json={}).json()
  assert first["code"] == second["code"] == app.code
  device.onroad = True
  app.collector = SimpleNamespace(is_parked=lambda: True)
  response = requests.post(base + "/api/show_code", json={})
  assert response.status_code == 200 and response.json()["pairing"]
  session = requests.Session()
  assert session.post(base + "/api/pair", json={"code": app.code, "name": "phone"}).status_code == 200
  assert not app.pairing_active()


def test_untrusted_code_request_requires_parking(env):
  app, device, base = env
  device.onroad = True
  assert requests.post(base + "/api/show_code", json={}).status_code == 403


def test_remote_request_only_displays_code_on_device(env, monkeypatch):
  app, device, base = env
  from openpilot.junpilot.web import server
  monkeypatch.setattr(server.ipaddress, "ip_address",
                      lambda address: SimpleNamespace(is_private=True, is_loopback=False))
  result = requests.post(base + "/api/show_code", json={}).json()
  assert result["pairing"] and "code" not in result
  assert app.code in device.alert

