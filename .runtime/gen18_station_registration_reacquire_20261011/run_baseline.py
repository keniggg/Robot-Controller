"""Replay only the two immutable original methods with the enhanced regression."""
import ast
import sys
from pathlib import Path
import pytest
import test_remote_modes
m=test_remote_modes.module
p=Path(__file__).parent/'source_before/src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py'
tree=ast.parse(p.read_text())
class ExplicitSuper(ast.NodeTransformer):
    def visit_Call(self,n):
        self.generic_visit(n)
        if isinstance(n.func,ast.Name) and n.func.id=='super' and not n.args and not n.keywords:
            n.args=[ast.Name(id='ModeAwareRemoteGrasp6DNode',ctx=ast.Load()),ast.Name(id='self',ctx=ast.Load())]
        return n
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='ModeAwareRemoteGrasp6DNode')
for name in ('_prepare_snapshot_geometry','_prepare_and_predict'):
    method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name)
    code=ast.fix_missing_locations(ExplicitSuper().visit(ast.Module(body=[method],type_ignores=[])))
    scope=dict(m.__dict__)
    exec(compile(code,str(p),'exec'),scope)
    setattr(m.ModeAwareRemoteGrasp6DNode,name,scope[name])
raise SystemExit(pytest.main(sys.argv[1:]))
