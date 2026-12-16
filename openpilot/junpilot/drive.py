"""주행 기록 묶음을 구글 드라이브(Apps Script 수신기)로 보낸다.

수신기 코드: openpilot/junpilot/apps_script/Code.gs
요청 본문(JSON): secret, bundle, name, part, total, data(base64)
"""
import base64
import json
from concurrent.futures import ThreadPoolExecutor
import os
import threading
import time

import requests

from openpilot.junpilot import store

CHUNK = 8 * 1024 * 1024  # 원본 8MB (base64 후 약 11MB, Apps Script 한도 50MB 이내)
PARALLEL = 8  # 구글 로그인 방식: 동시에 올리는 파일 수 (핫스팟 왕복 대기를 숨김, 업로드는 주로 정차 중이라 CPU 부담 적음)
# 분석 도구(Claude 드라이브 연결)는 10MB 넘는 파일을 못 받음 → 큰 파일은 9MB 조각(name.part00, part01…)으로 나눠 올림.
# 다시 합칠 때는 조각을 이름 순서대로 이어 붙이면 원본과 같음 (meta.json 'parts'에 원래 이름·크기 기록)
PART_SIZE = 9 * 1024 * 1024


def split_plan(name: str, size: int, part_size: int = PART_SIZE) -> list[tuple[str, int, int]]:
  """(올릴 이름, 시작 바이트, 길이) 목록. part_size 이하면 원래 이름 그대로 한 개."""
  if size <= part_size:
    return [(name, 0, size)]
  n = -(-size // part_size)
  return [(f"{name}.part{i:02d}", i * part_size, min(part_size, size - i * part_size)) for i in range(n)]


def get_config() -> dict:
  cfg = store.load("drive.json", {})
  return {"url": cfg.get("url", ""), "secret": cfg.get("secret", "")}


def set_config(url: str, secret: str) -> None:
  url, secret = url.strip(), secret.strip()
  if url and not url.startswith("https://script.google.com/"):
    raise ValueError("Apps Script 웹앱 주소(https://script.google.com/...)를 입력해 주세요.")
  store.save("drive.json", {"url": url, "secret": secret})


def _post(url: str, payload: dict, timeout: float = 120) -> None:
  # Apps Script는 302로 응답 주소를 넘겨준다. requests가 따라가서 결과 JSON을 받는다.
  r = requests.post(url, data=json.dumps(payload), headers={"Content-Type": "text/plain"}, timeout=timeout)
  r.raise_for_status()
  try:
    res = r.json()
  except ValueError as e:
    raise RuntimeError(f"수신기 응답이 올바르지 않아요: {r.text[:200]}") from e
  if not res.get("ok"):
    raise RuntimeError(f"수신기 오류가 발생했어요: {res.get('error', '알 수 없음')}")


class UploadJob:
  def __init__(self, bundle: str, files: list[tuple[str, str]], meta: dict, post=_post):
    """files: (드라이브에 저장할 이름, 장치 파일 경로) 목록"""
    self.bundle = bundle
    self.files = files
    self.meta = meta
    self.post = post
    self.total_bytes = sum(os.path.getsize(p) for _, p in files) + 1
    self.sent_bytes = 0
    self.state = "대기"
    self.error = ""
    self.started = time.time()  # noqa: TID251  벽시계 시각(표시용)
    self.finished: float | None = None
    self.link = ""  # 구글 로그인 방식일 때 올린 폴더 주소
    self.stats: dict = {}  # 올린 뒤 속도 정리 (병목이 어디인지 보려고)

  def status(self) -> dict:
    return {"bundle": self.bundle, "state": self.state, "error": self.error,
            "progress": min(100.0, round(100 * self.sent_bytes / self.total_bytes, 1)),
            "sent_bytes": self.sent_bytes, "total_bytes": self.total_bytes, "route": self.meta.get("route", ""),
            "files": [n for n, _ in self.files], "started": self.started, "finished": self.finished, "link": self.link, "stats": self.stats}

  def _send_bytes(self, cfg: dict, name: str, data_iter, total_parts: int):
    for part, chunk in enumerate(data_iter):
      payload = {"secret": cfg["secret"], "bundle": self.bundle, "name": name, "part": part, "total": total_parts,
                 "data": base64.b64encode(chunk).decode()}
      for attempt in range(3):
        try:
          self.post(cfg["url"], payload)
          break
        except Exception:
          if attempt == 2:
            raise
          time.sleep(2 * (attempt + 1))
      self.sent_bytes += len(chunk)

  def _run_gdrive(self):
    """구글 로그인으로 연결된 경우: 드라이브 API로 직접, '준파일럿/<묶음>' 폴더에 올림."""
    from openpilot.junpilot import gdrive
    root = gdrive.folder(gdrive.ROOT_FOLDER)
    sub = gdrive.folder(self.bundle, root["id"])
    self.link = sub.get("webViewLink", "")

    lock = threading.Lock()

    def add(n):
      with lock:
        self.sent_bytes += n
    pieces = []
    parts = {}
    for name, path in self.files:
      plan = split_plan(name, os.path.getsize(path))
      if len(plan) > 1:
        parts[name] = {"size": os.path.getsize(path), "parts": [p[0] for p in plan]}
      pieces += [(pname, path, start, length) for pname, start, length in plan]
    meta = json.dumps({**self.meta, "parts": parts}, ensure_ascii=False, indent=2).encode()
    gdrive.upload("meta.json", sub["id"], len(meta), [meta])

    t_lock = threading.Lock()
    spent = {"small_n": 0, "small_s": 0.0, "big_n": 0, "big_s": 0.0, "big_b": 0}

    def one(item):
      name, path, start, length = item
      t0 = time.monotonic()

      def chunks():
        with open(path, "rb") as f:
          f.seek(start)
          left = length
          while left > 0 and (b := f.read(min(gdrive.CHUNK, left))):
            left -= len(b)
            yield b
      gdrive.upload(name, sub["id"], length, chunks(), add)
      dt = time.monotonic() - t0
      with t_lock:
        k = "small" if length <= gdrive.MULTIPART_MAX else "big"
        spent[k + "_n"] += 1
        spent[k + "_s"] += dt
        if k == "big":
          spent["big_b"] += length
    # 휴대폰 핫스팟은 한 줄로 보내면 왕복 대기 때문에 느림: 파일 여러 개를 동시에 보냄
    # 큰 조각을 먼저 시작해야 마지막에 큰 파일 하나만 남아 기다리는 일이 없음
    pieces.sort(key=lambda it: -it[3])
    t_all = time.monotonic()
    with ThreadPoolExecutor(max_workers=PARALLEL) as ex:
      for _ in ex.map(one, pieces):
        pass
    el = time.monotonic() - t_all
    self.stats = {"seconds": round(el, 1), "files": len(pieces), "small_files": spent["small_n"], "big_files": spent["big_n"],
                  "small_avg_s": round(spent["small_s"] / spent["small_n"], 2) if spent["small_n"] else None,
                  "big_mbps": round(spent["big_b"] * 8 / 1e6 / spent["big_s"], 1) if spent["big_s"] else None,
                  "total_mbps": round(self.total_bytes * 8 / 1e6 / el, 1) if el > 0 else None}

  def _add_subtitles(self):
    """저화질 영상이 있으면 구간마다 자막(.srt)을 만들어 같이 올림 (영상과 같은 이름)."""
    vids = [(n, p) for n, p in self.files if n.endswith("_qcamera.ts")]
    if not vids:
      return
    from openpilot.junpilot import subtitles
    self.state = "자막 만드는 중"
    out_dir = os.path.join("/tmp", "junpilot_srt", self.bundle)
    for name, path in vids:
      srt = subtitles.for_video(path, out_dir)
      if srt:
        self.files.append((name[:-3] + ".srt", srt))
        self.total_bytes += os.path.getsize(srt)

  def run(self):
    cfg = get_config()
    try:
      try:
        self._add_subtitles()
      except Exception:
        pass  # 자막은 없어도 영상·로그는 올림
      from openpilot.junpilot import gdrive
      if gdrive.connected():
        self.state = "전송 중"
        self._run_gdrive()
        self.state = "완료"
        return
      if not cfg["url"] or not cfg["secret"]:
        raise RuntimeError("구글 드라이브가 연결되어 있지 않아요. 연결 탭에서 구글 로그인을 해 주세요.")
      self.state = "전송 중"
      meta = json.dumps(self.meta, ensure_ascii=False, indent=2).encode()
      self._send_bytes(cfg, "meta.json", [meta], 1)
      for name, path in self.files:
        size = os.path.getsize(path)
        parts = max(1, -(-size // CHUNK))

        def chunks(p=path):
          with open(p, "rb") as f:
            while True:
              b = f.read(CHUNK)
              if not b:
                break
              yield b
        self._send_bytes(cfg, name, chunks() if size else [b""], parts)
      self.state = "완료"
    except Exception as e:
      self.state = "실패"
      self.error = str(e)
    finally:
      self.finished = time.time()  # noqa: TID251  벽시계 시각(표시용)

  def start(self):
    threading.Thread(target=self.run, daemon=True).start()
