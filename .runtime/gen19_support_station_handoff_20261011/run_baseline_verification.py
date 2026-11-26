import hashlib,json,os,subprocess,sys,time
from pathlib import Path
stage=Path(__file__).resolve().parent
output=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen19_support_station_handoff')
assert Path('/media/zhuyupei/SanStand').is_mount()
output.mkdir(parents=True,exist_ok=True)
name=sys.argv[1];scope=sys.argv[2:]
paths={p for p in json.loads((stage/'baseline.json').read_text()) if p.endswith(('unknown_tabletop_perception.py','station_compute_wait_producer.py','station_compute_reacquisition.py'))}|set(x.split('::')[0] for x in scope)
def sources():return {p:hashlib.sha256((stage/p).read_bytes()).hexdigest() for p in sorted(paths)}
paths.add('source_before/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py')
before=sources();log=output/(name+'.log');xml=output/(name+'.xml');manifest=output/(name+'_manifest.json')
assert not any(p.exists() for p in (log,xml,manifest))
env=os.environ.copy();env.update(PYTHONNOUSERSITE='1',PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
env['PYTHONPATH']=':'.join([str(stage/'src/alicia_flexible_grasp_supervisor/src'),str(stage/'src/alicia_grasp_modes/src'),str(stage/'src/alicia_flexible_grasp_supervisor/tests'),str(stage/'src/alicia_grasp_modes/tests'),env.get('PYTHONPATH','')])
env['ROS_MASTER_URI']='http://127.0.0.1:1'
env['ROS_PACKAGE_PATH']=str(stage/'src')+':'+env.get('ROS_PACKAGE_PATH','')
cmd=['/usr/bin/python3',str(stage/'run_baseline.py'),'-q',*scope,'--junitxml='+str(xml),'-p','no:cacheprovider']
t0=time.monotonic()
with log.open('x') as f:r=subprocess.run(cmd,cwd=stage,env=env,stdout=f,stderr=subprocess.STDOUT)
after=sources();data=dict(command=cmd,cwd=str(stage),test_scope=scope,source_sha256=before,source_after_sha256=after,source_unchanged=before==after,returncode=r.returncode,elapsed_sec=time.monotonic()-t0)
manifest.write_text(json.dumps(data,indent=2)+'\n')
print(json.dumps(dict(manifest=str(manifest),returncode=r.returncode,source_unchanged=before==after)),flush=True)
print('\n'.join(log.read_text().splitlines()[-8:]),flush=True)
sys.exit(r.returncode if before==after else 2)
