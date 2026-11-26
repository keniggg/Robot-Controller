from pathlib import Path
import os,sys,json,hashlib,xml.etree.ElementTree as ET
import pytest
root=Path(__file__).resolve().parent
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z/verification') / os.environ['GEN11_TASK_RUN']
out.mkdir(parents=True,exist_ok=False)
for p in reversed([root/'src/alicia_grasp_modes/tests',root/'src/alicia_grasp_modes/src',root/'src/alicia_flexible_grasp_supervisor/src',root/'src/alicia_flexible_grasp_supervisor/tests']):sys.path.insert(0,str(p))
import test_task_modes as m
from alicia_grasp_modes import station_compute_wait_task as sm, station_contact_admission as helper
mods={'mode':m.module,'base':m.base,'task':sm,'helper':helper}
for v in mods.values():assert str(root) in v.__file__,v.__file__
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
imports={k:{'path':v.__file__,'sha256':sha(v.__file__)} for k,v in mods.items()}
files=sys.argv[1:]
bound=['src/alicia_grasp_modes/src/alicia_grasp_modes/'+f for f in ('station_compute_wait_task.py','station_contact_admission.py','station_compute_wait_remote.py','contact_station_remote.py')]+['src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py']+files
before={f:sha(root/f) for f in bound}
status=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(out/'pytest.xml')]+[str(root/f) for f in files])
after={f:sha(root/f) for f in bound}
cases=list(ET.parse(out/'pytest.xml').iter('testcase'))
counts={'tests':len(cases),'failures':sum(x.find('failure') is not None for x in cases),'errors':sum(x.find('error') is not None for x in cases),'skipped':sum(x.find('skipped') is not None for x in cases)}
passed=status==0 and before==after and counts['failures']==counts['errors']==counts['skipped']==0
result={'passed':passed,'counts':counts,'exit_code':status,'test_scope':files,'source_sha256':before,'source_unchanged':before==after,'imports':imports,'pytest_xml':str(out/'pytest.xml'),'pytest_xml_sha256':sha(out/'pytest.xml'),'command':sys.argv,'environment':{k:os.environ.get(k) for k in ['ROS_MASTER_URI','ROS_PACKAGE_PATH','PYTHONDONTWRITEBYTECODE','PYTHONNOUSERSITE','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']},'limits':['Offline tests with inert transport; no ROS master, services, physical actions or live source installation.','Helper/task provenance fixtures use real three-topic joins and original contract/context validators; independent three-actor tests cover full original admission and retirement.']}
(out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,sort_keys=True)+'\n')
print(json.dumps({'passed':passed,'counts':counts,'source_unchanged':before==after,'result_path':str(out/'result.json')}))
raise SystemExit(0 if passed else 1)
