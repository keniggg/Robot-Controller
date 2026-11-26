import hashlib
import json
from pathlib import Path
import subprocess
import sys

stage=Path(__file__).resolve().parent
plan=json.loads((stage/'plan.json').read_bytes())
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(work/'tools'))
from experiment_storage import select

storage=select('ssd',config_path=work/'.runtime/experiment_storage.json')
audit=storage.maintenance_root/plan['run_id']
identity=storage.validate(audit)
assert identity['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
dispatch=audit/'grasp_dispatch.json'
assert not dispatch.exists()
receipt=json.loads((audit/'DEPLOYMENT_COMPLETED.json').read_bytes())
assert receipt['status']=='runtime_handeye_static_readback_passed'
for k,v in dict(model_sha256=plan['identity']['model_sha256'],handeye_sha256=plan['identity']['handeye_sha256'],
                pair_sha256=plan['pair_sha256']).items():
    assert receipt[k]==v
binding=audit/'current_runtime_binding.json'
assert json.loads(binding.read_text())['parameters']['/mujoco_digital_twin/server_url']==plan['simulation_url']
source=stage/'run_once.py'
assert hashlib.sha256(source.read_bytes()).hexdigest()=='a3319a8109bab4a4a78d3e22143ff4b44ec55f9a688f94e6178322a820fbdb40'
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
# Reserve the one authorization before there is any visible dispatch.
with dispatch.open('x') as f:
    json.dump(dict(state='reserved',unit=unit,argv=argv),f,indent=2)
result=subprocess.run(argv,text=True,capture_output=True)
(audit/'grasp_dispatch_result.json').write_text(json.dumps(dict(unit=unit,returncode=result.returncode,
    stdout=result.stdout,stderr=result.stderr),indent=2)+'\n')
print(audit)
print(result.stdout+result.stderr,flush=True)
sys.exit(result.returncode)
