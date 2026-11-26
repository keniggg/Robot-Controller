"""Replay the immutable old support-gap ingress with the enhanced regression."""
import ast,sys
from pathlib import Path
import pytest
from test_locked_rgb_hold import module
p=Path(__file__).parent/'source_before/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'
tree=ast.parse(p.read_text())
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='UnknownTabletopPerception')
method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='_hold_missing_current_support')
code=ast.fix_missing_locations(ast.Module(body=[method],type_ignores=[]))
scope=dict(module.__dict__)
exec(compile(code,str(p),'exec'),scope)
setattr(module.UnknownTabletopPerception,'_hold_missing_current_support',scope[method.name])
raise SystemExit(pytest.main(sys.argv[1:]))
