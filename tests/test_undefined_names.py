"""No file uses a name that it never defines. The add-in and fusion_lib run only inside Fusion, so no other unit test
would notice: in v1.1 two functions of the add-in were lost and '1 turn' did nothing."""

import ast
import builtins
import pathlib

import pytest

ROOT = pathlib.Path(__file__).parent.parent
FILES = [p for d in ("*.py", "fusion_lib/*.py", "fusion_addins/*/*.py", "fusion_scripts/*/*.py", "tools/*.py") for p in ROOT.glob(d)]


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name)
def test_every_name_is_defined(path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    known = set(dir(builtins)) | {"__file__"}
    for n in ast.walk(tree):
        if isinstance(n, (ast.FunctionDef, ast.ClassDef)):
            known.add(n.name)
        elif isinstance(n, ast.arg):
            known.add(n.arg)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            known |= {(a.asname or a.name).split(".")[0] for a in n.names}
        elif isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store):
            known.add(n.id)
        elif isinstance(n, ast.ExceptHandler) and n.name:
            known.add(n.name)
    used = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}
    assert not used - known
