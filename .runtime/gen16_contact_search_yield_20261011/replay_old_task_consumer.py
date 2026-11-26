"""Pytest plugin: replace only the real task method with the frozen old body."""
import ast
from pathlib import Path
from alicia_grasp_modes import observe_return_task as live

def pytest_configure(config):
    path=Path(__file__).parent/'source_before/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py'
    tree=ast.parse(path.read_text())
    cls=next(node for node in tree.body if isinstance(node,ast.ClassDef) and node.name=='ObserveReturnTask')
    method=next(node for node in cls.body if isinstance(node,ast.FunctionDef) and node.name=='_observe_return_supplement_report')
    namespace=dict(live.__dict__)
    exec(compile(ast.Module(body=[method],type_ignores=[]),str(path),'exec'),namespace)
    live.ObserveReturnTask._observe_return_supplement_report=namespace[method.name]
