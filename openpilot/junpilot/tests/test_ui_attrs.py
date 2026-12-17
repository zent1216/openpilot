"""화면 코드에서 self.속성을 읽는데 어디서도 만들지 않으면, 주행 화면이 매 프레임 죽는다 (12/17 넥스트: self._longitudinal_control).
pyray 없이 문법 트리만 보고 확인한다."""
import ast
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# (파일, 그 클래스가 상속받는 파일들)
FILES = [
  ("selfdrive/ui/mici/onroad/model_renderer.py", ["selfdrive/ui/onroad/model_renderer.py", "system/ui/widgets/__init__.py"]),
  ("selfdrive/ui/mici/onroad/long_indicator.py", ["system/ui/widgets/__init__.py"]),
  ("junpilot/ui/mici_overlay.py", []),
]


def _attrs(path):
  tree = ast.parse(open(os.path.join(ROOT, path), encoding="utf-8").read())
  loads, stores = {}, set()
  for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
    for n in ast.walk(cls):
      if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
        stores.add(n.name)
      elif isinstance(n, ast.Assign) and cls.body and n in cls.body:
        for t in n.targets:
          if isinstance(t, ast.Name):
            stores.add(t.id)
      elif isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == "self":
        if isinstance(n.ctx, ast.Store):
          stores.add(n.attr)
        else:
          loads.setdefault(n.attr, n.lineno)
  return loads, stores


def test_every_self_attribute_read_is_defined():
  bad = []
  for path, bases in FILES:
    if not os.path.exists(os.path.join(ROOT, path)):
      continue
    loads, stores = _attrs(path)
    for b in bases:
      if os.path.exists(os.path.join(ROOT, b)):
        _, bs = _attrs(b)
        stores |= bs
    for name, line in loads.items():
      if name not in stores and not name.startswith("__"):
        bad.append(f"{path}:{line} self.{name}")
  assert not bad, "만들지 않은 속성을 읽음: " + ", ".join(bad)
