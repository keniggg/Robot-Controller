import json,os,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import unit_info,BROKER,DISPATCH
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
o=C/'pause_r1053';s,b=_storage(o,'ssd');o.mkdir()
p=C/'checkpoint/PAUSED.json';old=p.read_bytes();(o/'previous_pause.json').write_bytes(old)
write_new(o/'request.json',dict(at_utc_ns=time.time_ns(),user_request='先暂停',explicit_user_pause=True,
 resume_required=True,new_task_entries_authorized_after_pause=False,storage_binding=b))
atom(p,dict(user_paused=True,paused_utc_ns=time.time_ns(),request=reference(o/'request.json'),
 checkpoint=str(o/'PROGRESS.md'),automatic_resume=False,
 reason='explicit user pause; no new physics, services, tests or implementation work'))
units={u:unit_info(u) for u in [BROKER,DISPATCH,
 'simulation-gpu-render-task-r1035.service','simulation-render-data-r1034.service',
 'simulation-gpu-render-task-r1050.service','simulation-render-data-r1049.service',
 'simulation-load-r1036.service','simulation-resident-display-r1017.service']}
write_new(o/'units.json',units)
assert all(v.get('ActiveState') not in ('active','activating','deactivating')
 for u,v in units.items() if u!='simulation-resident-display-r1017.service'),units
(o/'latch_helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print('R1053 paused; all exact task/data/load units inactive; resident display retained')
