#!/usr/bin/python3
"""Forbid sockets/subprocesses and all evidence writes outside SanStand output."""
import json,os,platform,runpy,struct,sys,time
from pathlib import Path
R=Path(__file__).resolve().parent
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/verification/gen54_collision_geometry_r1')
assert os.path.ismount('/media/zhuyupei/SanStand')
sys.dont_write_bytecode=True
uname=os.uname()
platform.uname=lambda:platform.uname_result(*(tuple(uname)+(uname.machine,)))
platform.architecture=lambda *args,**kwargs:(str(8*struct.calcsize('P'))+'bit','ELF')
attempts=[]
def guard(event,args):
    denied=event.startswith(('socket.','subprocess.')) or event in ('os.system','os.exec','os.posix_spawn','os.fork','pty.spawn')
    if event=='open' and args and isinstance(args[0],(str,bytes,os.PathLike)):
        flags=args[2] if len(args)>2 and isinstance(args[2],int) else 0
        mode=args[1] if len(args)>1 and isinstance(args[1],str) else ''
        if flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND) or any(c in mode for c in 'wax+'):
            p=Path(os.fsdecode(args[0])).resolve()
            denied=OUT!=p and OUT not in p.parents
    if denied:
        attempts.append({'event':event,'detail':repr(args)[:500]})
        raise RuntimeError('offline geometry guard denied '+event)
sys.addaudithook(guard)
sys.path.insert(0,str(R))
started=time.perf_counter()
for name in ('analyze_original.py','refine_local_yaw.py'):
    runpy.run_path(str(R/name),run_name='__main__')
(OUT/'offline_guard_receipt.json').write_text(json.dumps(dict(denied_attempts=attempts,elapsed_wall_sec=time.perf_counter()-started,
    scripts=['analyze_original.py','refine_local_yaw.py'],ROS_initialized=False,sockets_allowed=False,subprocesses_allowed=False,
    writes_confined_to=str(OUT),physical_execution_authorized=False),indent=2)+'\n')
