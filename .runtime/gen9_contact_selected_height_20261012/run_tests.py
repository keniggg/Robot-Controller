#!/usr/bin/env python3
from pathlib import Path
import contextlib
import hashlib
import json
import os
import sys
import pytest

STAGE = Path(__file__).resolve().parent
OUTPUT = Path(sys.argv[1])
assert Path('/media/zhuyupei/SanStand').is_mount()
assert str(OUTPUT).startswith('/media/zhuyupei/SanStand/')
OUTPUT.mkdir(exist_ok=False)
scopes = sys.argv[2:] or [
    'src/alicia_flexible_grasp_supervisor/tests/test_selected_contact_height_recipe.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_contact_height_window_proposals.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_contact_height_retry_diagnostic.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_final_registered_orientation_resolution.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_contact_goal_necessary_rejection.py',
]
source = STAGE / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
source_sha = hashlib.sha256(source.read_bytes()).hexdigest()
with (OUTPUT / 'pytest.log').open('x') as log, contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
    result = pytest.main(['-q', '-p', 'no:cacheprovider', '--junitxml=' + str(OUTPUT / 'pytest.xml')] +
                         [str(STAGE / p) for p in scopes])
    module = sys.modules.get('remote_grasp6d_streaming_node')
    # Fixture uses direct importlib loading rather than sys.modules registration.
    fixture = sys.modules.get('test_remote_grasp6d_streaming')
    if fixture is not None:
        assert Path(fixture.remote_node.__file__).resolve() == source.resolve()
        assert hashlib.sha256(source.read_bytes()).hexdigest() == source_sha
    mode_fixture = sys.modules.get('test_remote_modes')
    if mode_fixture is not None:
        assert Path(mode_fixture.module.original.__file__).resolve() == source.resolve()
        assert Path(mode_fixture.module.__file__).resolve() == (STAGE / 'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py').resolve()
(OUTPUT / 'imports.json').write_text(json.dumps({'candidate_source': str(source),
    'source_sha256': source_sha, 'test_scope': scopes, 'returncode': result,
    'mode_original_import': mode_fixture.module.original.__file__ if mode_fixture is not None else None,
    'ROS_PACKAGE_PATH': os.environ.get('ROS_PACKAGE_PATH'),
    'mode_override_sha256': hashlib.sha256((STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py').read_bytes()).hexdigest()}, indent=2) + '\n')
print('\n'.join((OUTPUT / 'pytest.log').read_text().splitlines()[-45:]))
raise SystemExit(result)
