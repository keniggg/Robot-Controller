"""Run only the six selected Gen36 compute consumers from their captured argv."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

names={
    '/handeye_transform':'handeye_transform_node.py',
    '/perception_node':'perception_node.py',
    '/unknown_tabletop_perception':'unknown_tabletop_perception.py',
    '/remote_grasp6d_node':'mode_aware_remote_grasp6d.py',
    '/grasp_task_node':'mode_aware_grasp_task.py',
    '/grasp_mode_router':'mode_router.py',
}
spec=json.loads(Path(sys.argv[1]).read_text())
assert spec and set(spec)<=names.keys()
children=[]

def stop(_sig,_frame):
    raise KeyboardInterrupt('compute consumer unit stopping')

signal.signal(signal.SIGTERM,stop)
try:
    for name,entry in spec.items():
        args=entry['argv']
        assert args[0]=='/usr/bin/python3'
        assert Path(args[1]).name==names[name]
        assert '__name:='+name[1:] in args
        logfile=open(entry['output'],'ab',buffering=0)
        proc=subprocess.Popen(args,cwd=entry['cwd'],env=entry['env'],stdout=logfile,stderr=logfile)
        logfile.close()
        children.append((name,proc))
    while all(p.poll() is None for _,p in children):
        time.sleep(.2)
    raise SystemExit(1)
except KeyboardInterrupt:
    pass
finally:
    for _,p in children:
        if p.poll() is None:
            p.terminate()
    for _,p in children:
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            pass
