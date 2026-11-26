#!/usr/bin/env python3
"""Execute explicitly selected offline cases; all artifacts go to SanStand."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
parser.add_argument('selectors', nargs='+')
args = parser.parse_args()
out = Path(args.output).resolve()
assert Path('/media/zhuyupei/SanStand').is_mount()
assert str(out).startswith('/media/zhuyupei/SanStand/')
out.mkdir(exist_ok=False)
root = Path(__file__).resolve().parent
env = dict(os.environ, PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
           OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTEST_DISABLE_PLUGIN_AUTOLOAD='1')
env['PYTHONPATH'] = ':'.join(str(root/p) for p in ('', 'src/alicia_grasp_modes/src',
    'src/alicia_flexible_grasp_supervisor/src')) + ':' + env.get('PYTHONPATH', '')
command = [sys.executable, '-B', '-m', 'pytest', '-p', 'offline_guard', '-p', 'no:cacheprovider',
    '--basetemp=' + str(out/'tmp'), '--junitxml=' + str(out/'cases.xml'),
    '-q', '--disable-warnings', '--tb=short'] + args.selectors
before = resource.getrusage(resource.RUSAGE_CHILDREN)
started = time.monotonic()
with (out/'pytest.log').open('w') as log:
    completed = subprocess.run(command, cwd=str(root), env=env, stdout=log, stderr=subprocess.STDOUT)
usage = resource.getrusage(resource.RUSAGE_CHILDREN)
result = dict(exit_code=completed.returncode, wall_sec=time.monotonic()-started,
    child_cpu_sec=usage.ru_utime+usage.ru_stime-before.ru_utime-before.ru_stime,
    max_rss_kib=usage.ru_maxrss, command=command, source_sha256={
        str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (root/'offline_guard.py', root/'run_targeted.py',
            root/'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py',
            root/'src/alicia_grasp_modes/tests/test_station_initial_registration_pending.py')})
(out/'result.json').write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps(result, indent=2))
print((out/'pytest.log').read_text()[-8000:])
sys.exit(completed.returncode)
