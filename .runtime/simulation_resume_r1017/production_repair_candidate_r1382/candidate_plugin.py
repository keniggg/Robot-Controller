"""Load only the reviewed candidate robot modules before test collection.

Used only by the candidate test entry inside the existing kernel sandbox.
Original production files remain read-only and all other imports stay original.
"""
import hashlib
import importlib
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
W = ROOT.parents[2]
ROBOT = ROOT/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
NAMES = ('contact_geometry_baseline', 'contact_linear_compensation')


def _check_modules():
    for name in NAMES:
        module = sys.modules['alicia_flexible_grasp.robot.'+name]
        if Path(module.__file__).resolve() != ROBOT/(name+'.py'):
            raise RuntimeError('candidate module import bypassed: '+name)


def pytest_configure(config):
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('candidate verification requires kernel-isolated entry')
    for relative in ('src/alicia_flexible_grasp_supervisor/src',
                     'src/alicia_flexible_grasp_supervisor/tests'):
        path = str(W/relative)
        if path not in sys.path:
            sys.path.insert(0, path)
    for name in NAMES:
        if 'alicia_flexible_grasp.robot.'+name in sys.modules:
            raise RuntimeError('candidate must load before source-bound tests: '+name)
    package = importlib.import_module('alicia_flexible_grasp.robot')
    package.__path__.insert(0, str(ROBOT))
    for name in NAMES:
        importlib.import_module('alicia_flexible_grasp.robot.'+name)
    _check_modules()


def pytest_collection_finish(session):
    _check_modules()


def pytest_sessionfinish(session, exitstatus):
    _check_modules()
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    refs = {}
    for name in NAMES:
        path = Path(sys.modules['alicia_flexible_grasp.robot.'+name].__file__).resolve()
        refs[name] = dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    with (out/'candidate_import_receipt.json').open('x') as stream:
        json.dump(dict(candidate_modules=refs, tests_collected=len(session.items),
            collected_case_ids=[item.nodeid for item in session.items],
            exitstatus=int(exitstatus), hardware_connected=False, production_files_modified=False,
            scope='candidate test imports only; no deployment or real feedback'), stream,
            sort_keys=True, indent=2)
