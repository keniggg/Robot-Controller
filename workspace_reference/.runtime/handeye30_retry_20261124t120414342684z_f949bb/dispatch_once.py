import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

stage=Path(__file__).resolve().parent
plan=json.loads((stage/'plan.json').read_bytes())
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(work/'tools'))
from experiment_storage import select
storage=select('ssd',config_path=work/'.runtime/experiment_storage.json')
audit=storage.maintenance_root/plan['run_id']
identity=storage.validate(audit)
assert identity['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert (audit/'WORD_UPDATE.json').is_file()
assert not (audit/'grasp_dispatch.json').exists()
previous=Path(plan['deployment_dir'])
receipt=json.loads((previous/'DEPLOYMENT_COMPLETED.json').read_bytes())
assert receipt['status']=='runtime_handeye_static_readback_passed'
assert receipt['handeye_sha256']=='684bb794650fd5aef72c6568feca4ee92cb4d020abe6d1fa3568d6ece2be921c'
terminal=json.loads((previous/'attempt_terminal.json').read_bytes())
old_record=Path(terminal['record'])
storage.validate(old_record,subtree=storage.archive_root)
old_result=old_record/'command_result.json'
old_outcome=old_record/'recorder_outcome.json'
method='normal_close_already_observed'
if not old_outcome.exists():
    attempt=json.loads((old_record/'current_pair_attempt.json').read_bytes())
    assert attempt['runner_returncode']==3 and attempt['manual_return']['passed']
    assert attempt['finished_ns']>attempt['started_ns']
    assert terminal['manual_restored'] and not terminal['grasp_service_called']
    ready=json.loads((old_record/'recorder_ready.json').read_bytes())
    assert ready['record_dir']==str(old_record)
    pid=int(ready['pid'])
    assert pid>1
    process=Path('/proc')/str(pid)
    prior_unit=json.loads((previous/'grasp_dispatch_result.json').read_bytes())['unit']+'.service'
    if process.exists():
        argv=(process/'cmdline').read_bytes().split(b'\0')
        group=(process/'cgroup').read_text()
        assert str(work/'tools/record_grasp_keyframes_readonly.py').encode() in argv
        assert str(old_record).encode() in argv and '/'+prior_unit in group
        os.kill(pid,signal.SIGINT)
        method='graceful_close_of_previous_passive_recorder_after_terminal'
end=time.monotonic()+25
while time.monotonic()<end and not (old_result.is_file() and old_outcome.is_file()):
    time.sleep(.2)
assert old_result.is_file() and old_outcome.is_file(), 'previous passive recorder close not confirmed'
old=json.loads(old_result.read_bytes())
assert old['runner_finished'] and old['result']=='failure'
closed=json.loads(old_outcome.read_bytes())
assert closed['bag_closed']
(audit/'previous_recording_close.json').write_text(json.dumps(dict(record=str(old_record),method=method,bag_closed=True,
    result=old['result'],stop_reason=closed.get('stop_reason')),ensure_ascii=False,indent=2)+'\n')
source=stage/'run_once.py'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(source)==plan['runner_sha256']
original_binding=Path(plan['binding'])
assert sha(original_binding)==plan['binding_sha256']
binding=audit/'current_runtime_binding.json'
binding.write_bytes(original_binding.read_bytes())
assert sha(binding)==plan['binding_sha256']
data=json.loads(binding.read_text())
assert data['parameters']['/mujoco_digital_twin/server_url']=='http://127.0.0.1:8004'
unit=plan['run_id'].replace('_','-')+'-grasp-once'
argv=['systemd-run','--user','--unit='+unit,'--property=Type=exec','--property=Restart=no',
      '--property=WorkingDirectory='+str(work),
      '--property=StandardOutput=append:'+str(audit/'grasp_launcher.log'),
      '--property=StandardError=append:'+str(audit/'grasp_launcher.log'),
      '--setenv=ROS_MASTER_URI=http://localhost:11311','--setenv=PYTHONNOUSERSITE=1',
      '--setenv=OPENBLAS_NUM_THREADS=1','--setenv=OMP_NUM_THREADS=1','--setenv=GRASP_RESTART_BINDING='+str(binding),
      '--setenv=ROS_LOG_DIR='+str(audit/'grasp_launch_ros'),
      '/bin/bash','-c','source ./devel/setup.bash && exec "$@"','grasp-once',
      '/usr/bin/python3','-sB','-u',str(work/'tools/run_recorded_grasp.py'),
      '--storage-backend','ssd','--duration','600','--','/usr/bin/python3','-sB','-u',str(source)]
with (audit/'grasp_dispatch.json').open('x') as f:
    json.dump(dict(state='reserved',unit=unit,argv=argv),f,indent=2)
result=subprocess.run(argv,text=True,capture_output=True)
(audit/'grasp_dispatch_result.json').write_text(json.dumps(dict(unit=unit,returncode=result.returncode,
    stdout=result.stdout,stderr=result.stderr),indent=2)+'\n')
print(audit,flush=True)
print(result.stdout+result.stderr,flush=True)
sys.exit(result.returncode)
