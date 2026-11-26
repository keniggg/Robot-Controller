import os,sys,json,hashlib,time,subprocess
from pathlib import Path
stage=Path(__file__).resolve().parent
work=stage.parent.parent
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/gen3_analysis/observation_snapshot_scope')
out.mkdir(parents=True,exist_ok=True)
name=sys.argv[1]
source=stage/'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py'
test=stage/'src/alicia_grasp_modes/tests/test_observation_station_snapshot_scope.py'
files=[source,test]
for arg in sys.argv[2:]:
    path=Path(arg.split('::',1)[0])
    if path.is_file() and path.resolve() not in [p.resolve() for p in files]:files.append(path.resolve())
live_source=work/'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py'
live_before=hashlib.sha256(live_source.read_bytes()).hexdigest()
h=lambda: {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
before=h();env=dict(os.environ)
env['PYTHONDONTWRITEBYTECODE']='1';env['PYTHONNOUSERSITE']='1';env['TMPDIR']=str(out/'tmp');Path(env['TMPDIR']).mkdir(exist_ok=True)
env['PYTHONPATH']=':'.join([str(stage/'src/alicia_grasp_modes/src'),str(work/'src/alicia_grasp_modes/tests'),str(work/'src/alicia_flexible_grasp_supervisor/tests'),str(work/'src/alicia_flexible_grasp_supervisor/src'),env.get('PYTHONPATH','')])
cmd=['/usr/bin/python3','-m','pytest','-q','-p','no:cacheprovider']+(sys.argv[2:] or [str(test)])+['--junitxml='+str(out/(name+'.xml')),'--basetemp='+str(out/(name+'_tmp'))]
start=time.monotonic()
with (out/(name+'.log')).open('w') as log:r=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT)
after=h();manifest={'command':cmd,'source_sha256':before,'source_after_sha256':after,'source_unchanged':before==after,'returncode':r.returncode,'elapsed_sec':time.monotonic()-start,'environment':{'PYTHONPATH':env['PYTHONPATH'],'PYTHONNOUSERSITE':'1'},'ROS_calls':False,'hardware_access':False,'live_source_sha256':live_before,'live_source_unchanged':live_before==hashlib.sha256(live_source.read_bytes()).hexdigest()}
(out/(name+'_manifest.json')).write_text(json.dumps(manifest,indent=2)+'\n')
print((out/(name+'.log')).read_text()[-6500:]);print('returncode',r.returncode)
