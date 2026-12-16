import os
import re

HTML = os.path.join(os.path.dirname(__file__), "..", "web", "index.html")


def test_called_functions_are_defined():
  """관리 페이지에서 부르는 load*/gd*/nas* 함수가 실제로 정의돼 있어야 한다 (빠지면 탭 전체가 '불러오는 중'에 멈춘다)."""
  h = open(HTML, encoding="utf-8").read()
  defs = set(re.findall(r"function\s+(\w+)", h)) | set(re.findall(r"(?:const|let|var)\s+(\w+)\s*=", h))
  calls = set(re.findall(r"(?<![.\w])((?:load|gd|nas)[A-Z]\w*)\(", h))
  assert not sorted(c for c in calls if c not in defs)


def test_drive_upload_visible_without_dev_mode():
  # 12/15: 개발자 모드가 꺼지면 드라이브 보내기·원본 로그가 사라져 '파일 받기'만 남던 문제
  html = open(HTML, encoding="utf-8").read()
  for marker in ('id="job-card"', 'send-b', '<h2>드라이브로 보낼 것</h2>', '<h2>구글 드라이브 연결</h2>'):
    i = html.index(marker)
    tag = html[html.rfind('<', 0, i):html.index('>', i)]
    assert 'dev-only' not in tag, marker
