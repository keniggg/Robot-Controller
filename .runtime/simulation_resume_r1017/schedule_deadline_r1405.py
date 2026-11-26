"""Install exactly the user's new five-hour save-and-pause request."""
from datetime import datetime,timezone
import json,subprocess,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'deadline_r1405'
deadline=datetime(2026,11,13,20,42,49,tzinfo=timezone.utc)
assert not out.exists()
old=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert old['user_paused'] is False
assert old['resume']==reference(C/'resume_r1384/authorization.json')
storage,binding=_storage(out,'ssd');out.mkdir()
write_new(out/'previous_control.json',old)
P=C/'link_r1392/experiments/production_full_chain_r1394/physics'
registry=dict(schema=1,owned_tasks=[dict(unit='simulation-production-full-chain-r1394.service',
    output=str(P.parent),physics_output=str(P),source_manifest=reference(C/'source_manifest_r1403.json'),
    review_output=str(C/'runtime_review_r1395'))],
    owned_renders=[dict(unit='simulation-render-data-r1393.service',session=str(C/'render_task_r1393/session.json'),output=str(C/'render_task_r1393/broker'))],
    owned_cuda=[dict(session=str(C/'link_r1392/session.json'))])
write_new(out/'owned_registry.json',registry)
helper=B/'deadline_pause_r1405.py'
write_new(out/'request.json',dict(schema=1,user_request='设定5小时后先保存进度然后暂停',
    requested_utc='2026-11-13T15:42:49Z',duration_sec=18000,deadline_utc='2026-11-13T20:42:49Z',
    deadline_epoch_sec=deadline.timestamp(),campaign=str(C),registry_path=str(out/'owned_registry.json'),
    storage_binding=binding,helper=reference(helper),automatic_resume=False,
    progress_references=dict(loader_checks=str(C/'production_loader_checks_r1404/results.json'),
        qualification=str(C/'production_candidate_requalification_r1400/results.json'),
        runtime_plan=str(C/'production_full_chain_plan_r1390/runtime_criteria.json'))))
request=reference(out/'request.json')
atom(C/'checkpoint/PAUSED.json',dict(old,new_user_deadline='2026-11-13T20:42:49Z',timed_pause_request=request,
    automatic_resume=False))
cmd=['systemd-run','--user','--unit=simulation-deadline-pause-r1405',
    '--on-calendar=2026-11-13 20:42:49 UTC','--timer-property=AccuracySec=1s',
    '--property=WorkingDirectory='+str(W),'--property=RuntimeMaxSec=180','--property=TimeoutStopSec=15',
    '/usr/bin/python3','-B','-s',str(helper),'--request',str(out/'request.json')]
r=subprocess.run(cmd,capture_output=True,text=True,timeout=20)
write_new(out/'timer_install.json',dict(argv=cmd,returncode=r.returncode,stdout=r.stdout,stderr=r.stderr))
assert r.returncode==0,r.stderr
probe=subprocess.run(['/usr/bin/python3','-B','-s',str(helper),'--request',str(out/'request.json'),'--inspect-only'],
    cwd=W,capture_output=True,text=True,timeout=30)
write_new(out/'inspect_receipt.json',dict(returncode=probe.returncode,stdout=probe.stdout,stderr=probe.stderr))
assert probe.returncode==0,probe.stderr
status=subprocess.run(['systemctl','--user','show','simulation-deadline-pause-r1405.timer',
    '-p','ActiveState','-p','NextElapseUSecRealtime','-p','TimersCalendar'],capture_output=True,text=True,timeout=10)
write_new(out/'timer_status.json',dict(returncode=status.returncode,stdout=status.stdout,stderr=status.stderr))
assert 'ActiveState=active' in status.stdout,status.stdout
storage.validate(out,expected=binding)
print(json.dumps(dict(request=request,deadline_utc='2026-11-13T20:42:49Z',timer=status.stdout),ensure_ascii=False))
