#!/usr/bin/env python3
"""Import only the two proposed sources ahead of the actual offline tests."""
from pathlib import Path
import hashlib
import json
import sys

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
import alicia_grasp_modes
alicia_grasp_modes.__path__.insert(0, str(STAGE/'src/alicia_grasp_modes/src/alicia_grasp_modes'))
import alicia_grasp_modes.reachable_observation_views as candidate
import alicia_grasp_modes.observation_endpoint_precompute as prepared
import pytest

SCOPE = [
    'src/alicia_grasp_modes/tests/test_reachable_observation_views.py',
    'src/alicia_grasp_modes/tests/test_reachable_observation_optical_side.py',
    'src/alicia_grasp_modes/tests/test_observation_fk_first_strict.py',
    'src/alicia_grasp_modes/tests/test_reachable_observation_early_qualified.py',
    'src/alicia_grasp_modes/tests/test_reachable_observation_integration.py',
    'src/alicia_grasp_modes/tests/test_reachable_observation_exposure_tiers.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_observation_following_support.py',
    'src/alicia_flexible_grasp_supervisor/tests/test_observation_endpoint_support_bound.py',
]

if __name__ == '__main__':
    output = Path(sys.argv[1])
    scope = sys.argv[2:] or SCOPE
    assert Path('/media/zhuyupei/SanStand').is_mount()
    assert Path('/media/zhuyupei/SanStand') in output.resolve().parents
    output.mkdir(exist_ok=False)
    imports = {}
    for module in (candidate, prepared):
        path = Path(module.__file__).resolve()
        assert STAGE in path.parents
        imports[str(path.relative_to(STAGE))] = hashlib.sha256(path.read_bytes()).hexdigest()
    (output/'imports.json').write_text(json.dumps(dict(source_sha256=imports,test_scope=scope),indent=2)+'\n')
    with (output/'pytest.log').open('x') as log:
        oldout, olderr = sys.stdout, sys.stderr
        sys.stdout = sys.stderr = log
        try:
            status = pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(output/'pytest.xml')]+[str(WORK/p)for p in scope])
        finally:
            sys.stdout, sys.stderr = oldout, olderr
    print('\n'.join((output/'pytest.log').read_text().splitlines()[-30:]))
    raise SystemExit(status)
