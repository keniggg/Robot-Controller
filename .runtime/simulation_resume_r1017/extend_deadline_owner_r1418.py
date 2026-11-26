"""Retain the user's exact five-hour deadline and cover the declared B trial."""
import copy,json,subprocess,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'deadline_r1418';assert not out.exists()
request=reference(C/'deadline_r1405/request.json')
assert request['sha256']=='f5f487daac951636ad450bdf27021103bcdbac1cdd97258c5197aaea99c917d8'
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['timed_pause_request']==request
assert control['new_user_deadline']=='2026-11-13T20:42:49Z'
storage,binding=_storage(out,'ssd');out.mkdir()
registry=copy.deepcopy(json.loads((C/'deadline_r1405/owned_registry.json').read_bytes()))
P=C/'link_r1412/experiments/production_withheld_r1414/physics'
registry['owned_tasks'].append(dict(unit='simulation-production-withheld-r1414.service',
    output=str(P.parent),physics_output=str(P),source_manifest=reference(C/'source_manifest_r1403.json'),
    review_output=str(C/'runtime_review_r1415')))
registry['owned_renders'].append(dict(unit='simulation-render-data-r1413.service',
    session=str(C/'render_task_r1413/session.json'),output=str(C/'render_task_r1413/broker')))
registry['owned_cuda'].append(dict(session=str(C/'link_r1412/session.json')))
write_new(out/'owned_registry.json',registry)
helper=B/'deadline_pause_r1418.py'
write_new(out/'binding.json',dict(schema=1,original_request=request,helper=reference(helper),
    registry=reference(out/'owned_registry.json'),user_deadline_utc='2026-11-13T20:42:49Z',
    deadline_extended=False,reason='cover exactly the additional predeclared withheld B simulation; A already sealed',
    previous_timer='simulation-deadline-pause-r1405.timer',storage_binding=binding))
probe=subprocess.run(['/usr/bin/python3','-B','-s',str(helper),'--request',request['path'],'--inspect-only'],
    cwd=W,capture_output=True,text=True,timeout=30)
write_new(out/'inspect_receipt.json',dict(returncode=probe.returncode,stdout=probe.stdout,stderr=probe.stderr))
assert probe.returncode==0,probe.stderr
cmd=['systemd-run','--user','--unit=simulation-deadline-pause-r1418',
    '--on-calendar=2026-11-13 20:42:49 UTC','--timer-property=AccuracySec=1s',
    '--property=WorkingDirectory='+str(W),'--property=RuntimeMaxSec=180','--property=TimeoutStopSec=15',
    '/usr/bin/python3','-B','-s',str(helper),'--request',request['path']]
r=subprocess.run(cmd,capture_output=True,text=True,timeout=20)
write_new(out/'timer_install.json',dict(argv=cmd,returncode=r.returncode,stdout=r.stdout,stderr=r.stderr))
assert r.returncode==0,r.stderr
status=subprocess.run(['systemctl','--user','show','simulation-deadline-pause-r1418.timer',
    '-p','ActiveState','-p','NextElapseUSecRealtime'],capture_output=True,text=True,timeout=10)
assert 'ActiveState=active' in status.stdout,status.stdout
old=subprocess.run(['systemctl','--user','stop','simulation-deadline-pause-r1405.timer'],capture_output=True,text=True,timeout=10)
write_new(out/'timer_status.json',dict(new_status=status.stdout,old_timer_stop_returncode=old.returncode,
    old_timer_stop_stdout=old.stdout,old_timer_stop_stderr=old.stderr,original_request=request,
    user_deadline_changed=False))
assert old.returncode==0
storage.validate(out,expected=binding)
print(json.dumps(dict(timer=status.stdout,deadline_unchanged=True,original_request=request),ensure_ascii=False))
