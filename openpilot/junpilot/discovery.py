"""같은 핫스팟의 앱이 변경된 장치 주소를 찾는 UDP 검색."""
import hashlib
import hmac
import ipaddress
import json
import logging
import re
import secrets
import socket
import threading

from openpilot.junpilot import store

DISCOVERY_PORT = 8084
log = logging.getLogger("junpilot.discovery")


def device_id() -> str:
  saved = store.load("device_identity.json", {})
  identity = saved.get("id") if isinstance(saved, dict) else None
  if not isinstance(identity, str) or not re.fullmatch(r"[0-9a-f]{32}", identity):
    identity = secrets.token_hex(16)
    store.save("device_identity.json", {"id": identity})
  return identity


def reply(app, nonce: str, key_id: str, address: str, port: int) -> dict:
  if not re.fullmatch(r"[0-9a-f]{32}", nonce):
    raise ValueError("잘못된 검색 요청이에요.")
  if key_id and not re.fullmatch(r"[0-9a-f]{64}", key_id):
    raise ValueError("잘못된 연결 정보예요.")
  result = {"service": "junpilot", "protocol": 1, "id": app.device_id,
            "name": socket.gethostname()[:40], "host": address, "port": port, "nonce": nonce}
  # 주소를 바꿔 연결하기 전에 기존 장치가 토큰을 알고 있는지 확인한다.
  # 토큰 자체는 UDP 검색이나 인증 전 HTTP 요청으로 전송하지 않는다.
  for token in app.tokens():
    if key_id and hmac.compare_digest(hashlib.sha256(token.encode()).hexdigest(), key_id):
      message = f"{nonce}|{app.device_id}|{address}|{port}"
      result["proof"] = hmac.new(token.encode(), message.encode(), hashlib.sha256).hexdigest()
      break
  return result


def serve(app, http_port: int, discovery_port: int = DISCOVERY_PORT, stop=None):
  stop = stop or threading.Event()
  while not stop.is_set():
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("0.0.0.0", discovery_port))
        listener.settimeout(0.5)
        while not stop.is_set():
          try:
            packet, peer = listener.recvfrom(1024)
          except socket.timeout:
            continue
          try:
            client = ipaddress.ip_address(peer[0])
            if not client.is_private or client.is_unspecified or client.is_multicast:
              continue
            request = json.loads(packet)
            if request.get("service") != "junpilot-discover":
              continue
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
              route.connect(peer)
              address = route.getsockname()[0]
            response = reply(app, request.get("nonce", ""), request.get("key_id", ""), address, http_port)
            listener.sendto(json.dumps(response).encode(), peer)
          except (ValueError, TypeError, AttributeError, OSError):
            continue
    except OSError:
      log.exception("준파일럿 장치 검색 수신 실패")
      stop.wait(5)

