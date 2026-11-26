"""Load exact archived callback bodies into real offline fixture classes."""
import ast
import hashlib
import json
from pathlib import Path
import sys
import tarfile
import types

import pytest
import test_remote_modes

WORK = Path.cwd()
ARCHIVE = WORK/'.runtime/gen23_session_handoff_lock_20261010/source_before.tar'
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z/gen23_analysis/session_handoff_concurrency')
OUT.mkdir(parents=True, exist_ok=True)
mode = test_remote_modes.module.ModeAwareRemoteGrasp6DNode
evidence = {}


def cell(value):
    return (lambda: value).__closure__[0]


def replace_archived_method(path, method_name):
    with tarfile.open(str(ARCHIVE)) as archive:
        member = next(member for member in archive.getmembers() if member.name.endswith(path))
        source = archive.extractfile(member).read()
    tree = ast.parse(source.decode('utf-8'))
    body = next(node for cls in tree.body if isinstance(cls, ast.ClassDef)
                for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == method_name)
    owner = next(cls for cls in mode.__mro__ if method_name in cls.__dict__)
    original = owner.__dict__[method_name]
    # Compile in a class to preserve Python's zero-argument super closure;
    # bind that closure to the actual original fixture class, not a subclass.
    holder = ast.ClassDef(name='_ArchivedBody', bases=[], keywords=[], body=[body], decorator_list=[])
    compiled = ast.fix_missing_locations(ast.Module(body=[holder], type_ignores=[]))
    namespace = dict(original.__globals__)
    exec(compile(compiled, str(ARCHIVE)+'::'+path, 'exec'), namespace)
    archived = namespace['_ArchivedBody'].__dict__[method_name]
    closure = tuple(cell(owner) if key == '__class__' else value
                    for key, value in zip(archived.__code__.co_freevars, archived.__closure__ or ()))
    exact = types.FunctionType(archived.__code__, original.__globals__, method_name,
                               archived.__defaults__, closure or None)
    exact.__kwdefaults__ = archived.__kwdefaults__
    setattr(owner, method_name, exact)
    evidence[path] = dict(archive_member=member.name, archived_source_sha256=hashlib.sha256(source).hexdigest(),
                         callback=method_name, owner=owner.__name__)


replace_archived_method('src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py', 'replan_execution_cb')
replace_archived_method('src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py', '_observe_return_session_cb')
command = ['-q', '-p', 'no:cacheprovider',
    'src/alicia_grasp_modes/tests/test_observe_return_session_handoff_concurrency.py::test_session_cancels_real_worker_without_replan_holding_control_hostage',
    '--basetemp', str(OUT/'baseline_r2_tmp'), '--junitxml', str(OUT/'baseline_r2.xml')]
result = pytest.main(command)
report = dict(exit_code=result, archive=str(ARCHIVE), archive_sha256=hashlib.sha256(ARCHIVE.read_bytes()).hexdigest(),
    archived_callbacks=evidence, test_source_sha256=hashlib.sha256((WORK/'src/alicia_grasp_modes/tests/test_observe_return_session_handoff_concurrency.py').read_bytes()).hexdigest(),
    method='Exact archived AST callback bodies with original class super closure; actual fixture locks and worker wrapper retained.',
    limitations=['Inference body is a controlled cooperative long planner, not a real MoveIt call or ROS transport.',
                 'This proves the software lock ordering counterexample; GEN23 live lock ownership was not recorded.'])
(OUT/'baseline_r2_manifest.json').write_text(json.dumps(report, indent=2)+'\n')
sys.exit(result)
