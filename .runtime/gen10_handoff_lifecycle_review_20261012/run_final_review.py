"""Run the independent final lifecycle scope and bind an immutable delivery."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

W=Path(__file__).resolve().parents[2]
S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
ap=argparse.ArgumentParser();ap.add_argument('delivery',type=Path);ap.add_argument('output',type=Path)
a=ap.parse_args()
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
delivery=read(a.delivery);delivery_sha=sha(a.delivery)
assert delivery['passed']
stage=Path(delivery.get('candidate_root') or delivery['stage']).resolve()
rows=delivery['files']
for row in rows:
    expected=row.get('candidate_sha256') or row['sha256']
    assert sha(stage/row['path'])==expected,row['path']
    destination=W/row.get('destination',row['path'])
    assert (sha(destination) if destination.exists() else None)==row['base_sha256'],destination
scope=['src/alicia_grasp_modes/tests/test_gen10_handoff_history_independent.py',
       'src/alicia_grasp_modes/tests/test_gen10_producer_inflight_lifecycle.py',
       'src/alicia_grasp_modes/tests/test_supplement_measurement_admission.py']
bound={str(p.relative_to(stage)):sha(p) for p in (
    stage/'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py',
    stage/'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py',
    stage/'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_task.py',
    stage/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',
    stage/'src/alicia_grasp_modes/src/alicia_grasp_modes/supplement_measurement_admission.py',
    stage/'src/alicia_grasp_modes/tests/test_gen10_handoff_authority_independent.py',
    *[stage/p for p in scope])}
a.output.mkdir(parents=True,exist_ok=False)
env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:1',PYTHONDONTWRITEBYTECODE='1',
         PYTHONNOUSERSITE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
env['PYTHONPATH']=':'.join(str(stage/p) for p in (
    'src/alicia_grasp_modes/src','src/alicia_flexible_grasp_supervisor/src',
    'src/alicia_grasp_modes/tests','src/alicia_flexible_grasp_supervisor/tests'))+':'+env.get('PYTHONPATH','')
env['ROS_PACKAGE_PATH']=str(stage/'src')+':'+env.get('ROS_PACKAGE_PATH','')
attest='''import json,hashlib,sys
from pathlib import Path
from test_station_compute_wait_task import module
from test_unknown_stream import module as producer
import alicia_grasp_modes.station_compute_wait_task as wait
import pytest
mods=[module,module.original,producer,wait]
root=Path(sys.argv[1]).resolve()
result={m.__name__:{'path':str(Path(m.__file__).resolve()),'sha256':hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()} for m in mods}
assert all(str(Path(m.__file__).resolve()).startswith(str(root)+'/') for m in mods)
Path(sys.argv[2]).write_text(json.dumps(result,indent=2)+'\\n')
raise SystemExit(pytest.main(sys.argv[3:]))
'''
cmd=[sys.executable,'-c',attest,str(stage),str(a.output/'imports.json'),'-q','-p','no:cacheprovider',
     '--junitxml='+str(a.output/'pytest.xml'),*[str(stage/p) for p in scope]]
started=time.monotonic()
with (a.output/'pytest.log').open('x') as log:
    process=subprocess.run(cmd,env=env,cwd=W,stdout=log,stderr=subprocess.STDOUT)
counts=dict(tests=0,failures=0,errors=0,skipped=0)
for suite in ET.parse(a.output/'pytest.xml').getroot().iter('testsuite'):
    for key in counts: counts[key]+=int(suite.get(key,0))
unchanged=all(sha(stage/p)==h for p,h in bound.items()) and sha(a.delivery)==delivery_sha
passed=process.returncode==0 and unchanged and counts==dict(tests=40,failures=0,errors=0,skipped=0)
result=dict(passed=passed,delivery_sha256=delivery_sha,delivery=str(a.delivery),
    test_scope=scope,summary=counts,returncode=process.returncode,source_sha256=bound,
    source_unchanged=unchanged,elapsed_sec=time.monotonic()-started,command=cmd,
    no_hardware_actions=True,production_modified=False,
    environment={k:env[k] for k in ('ROS_MASTER_URI','PYTHONDONTWRITEBYTECODE','PYTHONNOUSERSITE',
        'OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','PYTHONPATH','ROS_PACKAGE_PATH')})
(a.output/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({k:result[k] for k in ('passed','summary','source_unchanged','elapsed_sec')},indent=2))
assert passed
