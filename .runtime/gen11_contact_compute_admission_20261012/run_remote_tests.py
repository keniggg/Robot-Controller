from pathlib import Path
import os,sys,json,hashlib
import xml.etree.ElementTree as ET
import pytest
root=Path(__file__).resolve().parent
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z/verification/gen11_contact_remote_stage')
out=out / os.environ.get('GEN11_REMOTE_RUN', 'initial')
out.mkdir(parents=True,exist_ok=False)
for p in reversed([root/'src/alicia_grasp_modes/tests',root/'src/alicia_grasp_modes/src',root/'src/alicia_flexible_grasp_supervisor/src',root/'src/alicia_flexible_grasp_supervisor/tests']):sys.path.insert(0,str(p))
import test_remote_modes as m
from alicia_grasp_modes import station_compute_wait_remote as sm
assert str(root) in m.module.__file__,m.module.__file__
assert str(root) in m.base.__file__,m.base.__file__
assert str(root) in sm.__file__,sm.__file__
imports={k:{'path':getattr(v,'__file__'),'sha256':hashlib.sha256(Path(getattr(v,'__file__')).read_bytes()).hexdigest()} for k,v in [('mode',m.module),('base',m.base),('station',sm)]}
print(json.dumps({'imports':imports},sort_keys=True),flush=True)
files=sys.argv[1:] or ['src/alicia_grasp_modes/tests/test_gen11_contact_remote_receipt.py','src/alicia_grasp_modes/tests/test_station_compute_work_handoff.py']
owned=['src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py','src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py','src/alicia_grasp_modes/src/alicia_grasp_modes/contact_station_remote.py','src/alicia_grasp_modes/tests/test_gen11_contact_remote_receipt.py']
bound=owned+['src/alicia_grasp_modes/src/alicia_grasp_modes/station_contact_admission.py']
before={f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in bound}
status=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(out/'pytest.xml')]+[str(root/f) for f in files])
after={f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in bound}
cases=list(ET.parse(out/'pytest.xml').iter('testcase'))
counts={'tests':len(cases),'failures':sum(x.find('failure') is not None for x in cases),'errors':sum(x.find('error') is not None for x in cases),'skipped':sum(x.find('skipped') is not None for x in cases)}
passed=status==0 and before==after and counts['failures']==counts['errors']==counts['skipped']==0
result={'schema':1,'passed':passed,'counts':counts,'exit_code':status,'test_scope':files,'source_sha256':before,'source_unchanged':before==after,'imports':imports,'files':[{'path':f,'candidate_sha256':before[f],'base_sha256':hashlib.sha256((root.parents[1]/f).read_bytes()).hexdigest() if (root.parents[1]/f).exists() else None} for f in owned], 'pytest_xml':str(out/'pytest.xml'),'pytest_xml_sha256':hashlib.sha256((out/'pytest.xml').read_bytes()).hexdigest(), 'environment':{k:os.environ.get(k) for k in ['ROS_MASTER_URI','ROS_PACKAGE_PATH','PYTHONDONTWRITEBYTECODE','PYTHONNOUSERSITE','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']}, 'command':sys.argv, 'coverage_limits':['Synthetic source pixels/contact geometry exercise provenance and original callback/audit/retirement logic; physical grasp quality and task-to-real-producer ACKs are separately covered by independent three-actor tests.','No ROS master/services/actions, hardware commands or production installation executed.'], 'history':{'r1':'23 fixture failures: initial synthetic plan omitted canonical candidate source; original 26 work handoff tests passed.', 'r2_r3':'49 pass; r3 requires genuine canonical source/geometry/VALID_3D evidence and computed plan ID.', 'r4':'57 pass including actual audit/fsync input-lock concurrency and wait cancellations.', 'r5':'145 pass/1 fail: original-source contradiction after MOVE timer removed planning reference failed to revoke retained proposal. Corrected retirement/proof cleanup.', 'r6':'146 pass: new46 + original work26 + original retirement74.', 'r7':'144 pass: removed three NEW tests for mistakenly added old-station source/monotonic/q gate in publication-provenance hook; added MOVE+1.6 sec continued inputs/SDK positive case. Original work26 and retirement74 unchanged; live geometry/feedback gates remain on original task and producer paths.'}}
(out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,sort_keys=True)+'\n')
print(json.dumps({'passed':passed,'counts':counts,'source_unchanged':before==after,'result_path':str(out/'result.json')},sort_keys=True),flush=True)
raise SystemExit(0 if passed else 1)
