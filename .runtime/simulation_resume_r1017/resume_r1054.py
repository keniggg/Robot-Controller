import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import BROKER,DISPATCH,unit_info
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'resume_r1054';s,b=_storage(o,'ssd');o.mkdir()
pause=C/'checkpoint/PAUSED.json';old=pause.read_bytes();assert json.loads(old)['user_paused'];(o/'previous_pause.json').write_bytes(old)
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-gpu-render-task-r1035.service','simulation-render-data-r1034.service','simulation-gpu-render-task-r1050.service','simulation-render-data-r1049.service','simulation-resident-display-r1017.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for u,v in units.items() if u!='simulation-resident-display-r1017.service')
assert shutil.disk_usage(C).free>7*1024**3
write_new(o/'authorization.json',dict(at_utc_ns=time.time_ns(),user_request='恢复继续,使用子代理',explicit_resume=True,subagents_authorized=True,new_user_deadline=None,previous_pause=reference(o/'previous_pause.json'),prior_checkpoint=reference(C/'checkpoint/PROGRESS_R1053.json'),hardware_authorized=False,lift_authorized=False))
write_new(o/'criteria.json',dict(authorization=reference(o/'authorization.json'),maximum_complete_task_entries=1,
 first_steps='finish local SDK barrier and bounded sensor finalization wiring, freeze source, perform controlled isolated checks before one actual world task',
 existing_plans=[reference(C/p) for p in ['reference_barrier_plan_r1038/criteria.json','finalization_plan_r1041/criteria.json']],
 scope='independent actual supplemental-view to bilateral loaded closure; realtime acceptance separate',
 units=units,resources=resources(),free_bytes=shutil.disk_usage(C).free,storage_binding=b))
atom(pause,dict(user_paused=False,resume=reference(o/'authorization.json'),new_user_deadline=None,automatic_resume=False))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print(json.dumps(dict(resumed=True,display=units['simulation-resident-display-r1017.service'],free_GiB=shutil.disk_usage(C).free/1024**3),ensure_ascii=False))
