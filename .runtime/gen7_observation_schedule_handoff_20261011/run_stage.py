import hashlib,json,os,subprocess,sys,time
from pathlib import Path
s=Path(__file__).resolve().parent
root=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z')
assert Path('/media/zhuyupei/SanStand').is_mount()
out=root/'verification/gen7_observation_schedule_handoff'/sys.argv[1];out.parent.mkdir(parents=True,exist_ok=True)
scope=sys.argv[2:]
files=[p for p in s.rglob('*') if p.is_file() and p.suffix in ['.py','.json','.yaml','.xml'] and 'source_before' not in p.parts]
def hashes(): return {str(p.relative_to(s)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
before=hashes();start=time.monotonic()
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1');env['PYTHONPATH']=':'.join([str(s/'src/alicia_grasp_modes/src'),str(s/'src/alicia_flexible_grasp_supervisor/src'),str(s/'src/alicia_flexible_grasp_supervisor/tests'),env.get('PYTHONPATH','')])
env['ROS_PACKAGE_PATH']=str(s/'src')+':'+env.get('ROS_PACKAGE_PATH','')
cmd=['/usr/bin/python3','-m','pytest','-q',*scope,'-p','no:cacheprovider','--basetemp='+str(out)+'_tmp','--junitxml='+str(out)+'.xml']
with Path(str(out)+'.log').open('x') as h:r=subprocess.run(cmd,cwd=s,env=env,stdout=h,stderr=subprocess.STDOUT)
after=hashes();Path(str(out)+'_manifest.json').write_text(json.dumps(dict(command=cmd,source_sha256=before,source_after_sha256=after,source_unchanged=before==after,returncode=r.returncode,elapsed_sec=time.monotonic()-start),indent=2)+'\n')
print('\n'.join(Path(str(out)+'.log').read_text().splitlines()[-35:]));sys.exit(r.returncode)
