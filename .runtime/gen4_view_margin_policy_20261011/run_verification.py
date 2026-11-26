import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen4_view_margin_policy')
run = sys.argv[1]
OUT.mkdir(parents=True, exist_ok=True)
baseline = json.loads((STAGE/'baseline.json').read_text())
scope = json.loads((STAGE/'test_scope.json').read_text())
files = baseline['production_files'] + scope + ['src/alicia_flexible_grasp_supervisor/tests/fixtures/gen4_view_margin_policy.json']
def hashes(root):
    return {rel: hashlib.sha256((root/rel).read_bytes()).hexdigest() for rel in files}
before = hashes(STAGE)
live_before = {rel: hashlib.sha256((WORK/rel).read_bytes()).hexdigest() for rel in baseline['production_files']}
env = os.environ.copy()
env['PYTHONNOUSERSITE'] = '1'
env['PYTHONDONTWRITEBYTECODE'] = '1'
python_paths = [STAGE/'src/alicia_grasp_modes/src', STAGE/'src/alicia_flexible_grasp_supervisor/src', STAGE/'src/alicia_flexible_grasp_supervisor/tests', STAGE/'src/alicia_grasp_modes/tests']
env['PYTHONPATH'] = ':'.join(map(str, python_paths)) + ':' + env.get('PYTHONPATH', '')
env['ROS_PACKAGE_PATH'] = str(STAGE/'src') + ':' + env.get('ROS_PACKAGE_PATH', '')
env['TMPDIR'] = str(OUT/'tmp')
Path(env['TMPDIR']).mkdir(exist_ok=True)
command = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', '--disable-warnings',
           '--junitxml='+str(OUT/(run+'.xml')), '--basetemp='+str(OUT/(run+'_tmp'))] + scope
start = time.monotonic()
with (OUT/(run+'.log')).open('w') as log:
    result = subprocess.run(command, cwd=str(STAGE), env=env, stdout=log, stderr=subprocess.STDOUT)
after = hashes(STAGE)
live_after = {rel: hashlib.sha256((WORK/rel).read_bytes()).hexdigest() for rel in baseline['production_files']}
manifest = dict(command=command, cwd=str(STAGE), source_sha256=before,
                source_after_sha256=after, source_unchanged=before == after,
                production_before_sha256=live_before, production_after_sha256=live_after,
                production_unchanged=live_before == live_after == baseline['base_sha256'],
                pythonpath=env['PYTHONPATH'], ros_package_path=env['ROS_PACKAGE_PATH'],
                exit_code=result.returncode, wall_seconds=time.monotonic()-start,
                scope='Offline isolated stage. No ROS graph or hardware commands.')
for kind in ('log', 'xml'):
    path = OUT/(run+'.'+kind)
    if path.exists(): manifest[kind] = dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
(OUT/(run+'_manifest.json')).write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(dict(exit_code=result.returncode, source_unchanged=before==after,
                     production_unchanged=manifest['production_unchanged'], manifest=str(OUT/(run+'_manifest.json')))))
print('\n'.join((OUT/(run+'.log')).read_text().splitlines()[-30:]))
sys.exit(result.returncode)
