import json
import os
from pathlib import Path
import resource
import sys
import time
import platform
platform._uname_cache = platform.uname_result(*os.uname(), '')

HERE = Path(__file__).resolve().parent
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/depth_stage_probe_validation_r1/pilot_r4')
import tempfile
tempfile.tempdir = str(OUT/'engine_tmp')
os.environ['TMPDIR'] = tempfile.tempdir
sys.path.insert(0, str(HERE/'src'))
sys.dont_write_bytecode = True
resource.setrlimit(resource.RLIMIT_CPU, (120, 120))
denied = []
def reject(event, detail):
    denied.append(dict(event=event, detail=str(detail)[:300]))
    raise RuntimeError('offline guard: '+event)
def under_output(path):
    path = Path(path).resolve()
    return path == OUT or OUT in path.parents
def guard(event, args):
    if event.startswith(('socket.connect', 'socket.bind', 'subprocess.Popen', 'os.system', 'os.fork', 'os.exec')):
        reject(event, args[:2])
    if event == 'import' and args[0].split('.')[0] in {'rospy','rosgraph','rosbag','pyrealsense2','serial'}:
        reject(event, args[0])
    if event == 'open':
        name, mode, flags = args
        if isinstance(name, str) and name.startswith('/dev/') and name not in ('/dev/null','/dev/urandom'):
            reject(event, name)
        writing = bool((flags or 0) & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND))
        if writing and name != '/dev/null':
            if isinstance(name, int):
                permitted = under_output(os.readlink('/proc/self/fd/'+str(name)))
            elif os.path.isabs(name):
                permitted = under_output(name)
            else:
                # os.open's audit record omits dir_fd. Verify the writer's held
                # external FD, rather than treating a relative name as CWD.
                frame = sys._getframe(1)
                owner = frame.f_locals.get('self')
                fd = getattr(owner, '_fd', None)
                permitted = (frame.f_code.co_name == '_write_bytes' and fd is not None
                             and under_output(os.readlink('/proc/self/fd/'+str(fd))))
            if not permitted:
                reject(event, name)
    if event == 'os.mkdir':
        path, mode, fd = args
        actual = Path(path) if os.path.isabs(path) else Path(os.readlink('/proc/self/fd/'+str(fd)))/path
        if not under_output(actual):
            reject(event, str(actual))

sys.stdout = open(OUT/'console.log', 'w', buffering=1)
sys.stderr = sys.stdout
sys.addaudithook(guard)
import pytest
class Collection:
    def pytest_collection_finish(self, session):
        (OUT/'collection.json').write_text(json.dumps([item.nodeid for item in session.items],indent=2)+'\n')
started = time.monotonic()
code = pytest.main(['-q', '-s', '--confcutdir='+str(HERE), '-p', 'no:cacheprovider', '--basetemp='+str(OUT/'tmp'),
                    '--junitxml='+str(OUT/'junit.xml'), str(HERE/'tests/test_depth_stage_probe.py')], plugins=[Collection()])
result = dict(exit_code=int(code), wall_sec=time.monotonic()-started, denied=denied,
              numpy_version=getattr(sys.modules.get('numpy'),'__version__',None),
              cv2_version=getattr(sys.modules.get('cv2'),'__version__',None),
              python=sys.version, cpu_seconds=resource.getrusage(resource.RUSAGE_SELF).ru_utime,
              maxrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
              device_or_ROS_access_allowed=False, subprocess_or_network_allowed=False)
(OUT/'execution.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(result))
sys.exit(code)
