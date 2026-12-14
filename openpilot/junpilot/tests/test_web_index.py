import os
import re

HTML = os.path.join(os.path.dirname(__file__), "..", "web", "index.html")


def test_called_functions_are_defined():
  """관리 페이지에서 부르는 load*/gd*/nas* 함수가 실제로 정의돼 있어야 한다 (빠지면 탭 전체가 '불러오는 중'에 멈춘다)."""
  h = open(HTML, encoding="utf-8").read()
  defs = set(re.findall(r"function\s+(\w+)", h)) | set(re.findall(r"(?:const|let|var)\s+(\w+)\s*=", h))
  calls = set(re.findall(r"(?<![.\w])((?:load|gd|nas)[A-Z]\w*)\(", h))
  assert not sorted(c for c in calls if c not in defs)
