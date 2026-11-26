"""Disposable kernel namespace, frozen input mounts, no device inheritance."""
import hashlib
import json
import os
import subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PRIOR=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04")
OUT=ROOT/'restored_state'
def read(p):return json.loads(p.read_bytes())
assert read(ROOT/'certificate_binding/identity.json')['passed']
assert not (OUT/'restore_attempt.json').exists()
empty=ROOT/'isolation/empty'
empty.mkdir(exist_ok=True)
assert not any(empty.iterdir())
locked=read(PRIOR/'restore_design/locked_inputs.json')
runtime=Path(locked['inputs']['runtime___init__.py']['path']).parent
env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','LC_ALL':'C.UTF-8','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','MUJOCO_GL':'disable','INTEGRATED_SANDBOX':'1','INTEGRATED_HOST_NET_NS':os.readlink('/proc/self/ns/net'),'SIMULATION_VALIDATION_OUTPUT':str(OUT),'PYTHONDONTWRITEBYTECODE':'1','PYTHONNOUSERSITE':'1'}
env.update({'HOST_NS_'+s:os.readlink('/proc/self/ns/'+s) for s in ['pid','mnt','net']})
argv=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--cap-drop','ALL','--ro-bind','/','/','--ro-bind',str(ROOT.parent),str(ROOT.parent),'--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(runtime/'plugin'),'--bind',str(OUT),str(OUT),'--chdir',str(OUT),'/usr/bin/python3','-I','-B','-S',str(ROOT/'source_snapshot/restore_once.py')]
info={'argv':argv,'environment':env,'close_fds':True,'stdin':'/dev/null','stdout_stderr':'isolation/child.log','worker':'NONE','output_mount':str(OUT),'child_script_sha256':hashlib.sha256((ROOT/'source_snapshot/restore_once.py').read_bytes()).hexdigest()}
p=ROOT/'isolation'
with (p/'command.json').open('x') as f: json.dump(info,f,indent=2)
with (p/'child.log').open('xb') as log:
    res=subprocess.run(argv,env=env,close_fds=True,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,timeout=90)
with (p/'process_exit.json').open('x') as f: json.dump({'exit_code':res.returncode,'child_finished':True},f,indent=2)
raise SystemExit(res.returncode)
