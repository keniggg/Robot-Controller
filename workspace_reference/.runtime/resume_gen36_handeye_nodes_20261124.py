"""Dispatch existing Gen36 entry points for the user's manual alignment phase."""
import datetime,hashlib,importlib.util,json,subprocess,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
OLD=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')
spec=importlib.util.spec_from_file_location('storage',W/'tools/experiment_storage.py')
storage=importlib.util.module_from_spec(spec);spec.loader.exec_module(storage)
selected=storage.select('ssd');identity=selected.validate()
tag=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ').lower()
out=selected.ros_log_root/('full_latest_gen36_handeye_resume_'+tag)
selected.validate(out);out.mkdir(exist_ok=False)
Path('/tmp/current_handeye_restart_session').write_text(str(out))
def save(n,d):
    with (out/n).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
save('operator_request.json',dict(source='actual_user_message',user_message='你要重新启动各节点和上位机，然后我移动机械臂对准标定板，然后你再自动的调整机械臂进行不同的位姿取景',scope='Restore existing nodes and GUI for user manual alignment; no automatic grasp or motion dispatched by this launcher',startup_positive_enable=True,torque_disable_commands=False,temperature_queries=False,storage=identity,utc_ns=time.time_ns()))
for port in (11311,8002):
    run=subprocess.run(['ss','-H','-ltn',f'sport = :{port}'],capture_output=True,text=True,check=True)
    if run.stdout.strip():
        save('listener_conflict.json',dict(port=port,stdout=run.stdout));raise RuntimeError('existing listener; no replacement')
sources=[W/'.runtime/start_full_latest_gen36_20261016.sh',W/'.runtime/full_latest_gen36_single_observation_20261016.launch',W/'.runtime/full_latest_no_skin_20261010.launch',W/'.runtime/full_startup_candidate/candidate_simulation_startup.py',W/'tools/experiment_storage.py',Path(__file__)]
save('launch_sources.json',{str(p):sha(p) for p in sources})
for component in ('simulation','core'):
    original=json.loads((OLD/(component+'_dispatch.json')).read_text())
    unit=f'alicia-gen36-{component}-{tag}'
    env=selected.environment(out/(component+'_ros'),session=out)
    cmd=['systemd-run','--user','--unit='+unit,'--collect','--property=Type=exec','--property=Restart=no','--property=WorkingDirectory='+str(W),'--property=StandardOutput=append:'+str(out/(component+'.log')),'--property=StandardError=append:'+str(out/(component+'.log'))]
    cmd+=['--setenv='+k+'='+v for k,v in env.items()]
    cmd+=original['program']
    selected.validate(out,expected=identity)
    requested=time.time_ns();r=subprocess.run(cmd,capture_output=True,text=True,timeout=30)
    save(component+'_dispatch.json',dict(unit=unit,program=original['program'],command=cmd,source_dispatch=str(OLD/(component+'_dispatch.json')),source_dispatch_sha256=sha(OLD/(component+'_dispatch.json')),exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr,requested_ns=requested,storage=identity))
    print(json.dumps(dict(component=component,unit=unit,exit_code=r.returncode,stderr=r.stderr,out=str(out)),ensure_ascii=False),flush=True)
    if r.returncode:raise RuntimeError('dispatch failed; no automatic retry')
