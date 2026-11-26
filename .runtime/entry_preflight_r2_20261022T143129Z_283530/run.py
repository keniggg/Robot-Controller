import json, os, platform, resource, sys, tempfile, time
from pathlib import Path
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/depth_stage_probe_validation_r1/entry_preflight_r2_20261022T143129Z_283530')
SOURCE=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/entry_preflight_r2_20261022T143129Z_283530')
sys.dont_write_bytecode=True
platform._uname_cache=platform.uname_result(*os.uname(), '')
tempfile.tempdir=str(OUT/'engine_tmp')
os.environ['TMPDIR']=tempfile.tempdir
denied=[]
def reject(event, detail):
 denied.append(dict(event=event,detail=str(detail)[:200]))
 raise RuntimeError('offline validation guard: '+event)
def guard(event,args):
 if event.startswith(('socket.connect','socket.bind','subprocess.Popen','os.system','os.fork','os.exec')): reject(event,args[:2])
 if event=='import' and args[0].split('.')[0] in {'rospy','rosgraph','rosbag','pyrealsense2','serial'}: reject(event,args[0])
 if event=='open':
  name,mode,flags=args
  if isinstance(name,str) and name.startswith('/dev/') and name not in ('/dev/null','/dev/urandom'):reject(event,name)
  if (flags or 0)&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND) and name!='/dev/null':
   path=Path(os.readlink('/proc/self/fd/'+str(name))) if isinstance(name,int) else Path(name).resolve()
   if path!=OUT and OUT not in path.parents:reject(event,name)
 if event=='os.mkdir':
  path,mode,fd=args
  path=Path(path).resolve()
  if path!=OUT and OUT not in path.parents:reject(event,str(path))
sys.stdout=open(OUT/'console.log','w',buffering=1)
sys.stderr=sys.stdout
sys.addaudithook(guard)
import pytest
class Collection:
 def pytest_collection_finish(self,session):
  (OUT/'collection.json').write_text(json.dumps([x.nodeid for x in session.items],indent=2)+'\n')
started=time.monotonic()
usage0=resource.getrusage(resource.RUSAGE_SELF)
code=pytest.main(['-q','-s','--confcutdir='+str(SOURCE),'-p','no:cacheprovider','--basetemp='+str(OUT/'tmp'),'--junitxml='+str(OUT/'junit.xml'),str(SOURCE/'depth_stage_probe_candidate/tests/test_depth_stage_camera_entry.py')],plugins=[Collection()])
usage=resource.getrusage(resource.RUSAGE_SELF)
status=Path('/proc/self/status').read_text().splitlines()
result=dict(exit_code=int(code),wall_sec=time.monotonic()-started,cpu_user_sec=usage.ru_utime-usage0.ru_utime,cpu_system_sec=usage.ru_stime-usage0.ru_stime,rusage_maxrss_kib=usage.ru_maxrss,proc_memory={x.split(':',1)[0]:x.split(':',1)[1].strip() for x in status if x.startswith(('VmRSS:','VmHWM:'))},denied=denied,python=sys.version,loadavg=list(os.getloadavg()),cpu_affinity=sorted(os.sched_getaffinity(0)),device_or_ROS_access_allowed=False,subprocess_or_network_allowed=False)
(OUT/'execution.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(result))
sys.exit(code)
