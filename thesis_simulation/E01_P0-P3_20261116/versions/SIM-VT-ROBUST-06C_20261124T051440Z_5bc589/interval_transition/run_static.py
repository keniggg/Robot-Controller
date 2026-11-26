"""Run the given local proof script with only its output directories writable."""
import argparse,json,os,sys,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
lock=root.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
runtime=Path(json.loads(lock.read_bytes())['inputs']['runtime___init__.py']['path']).parent
folder=root/'interval_transition'
empty=folder/'empty'
empty.mkdir(exist_ok=True)
assert not list(empty.iterdir())
permitted={'boundary_graph.py','finite_graph.py','stability.py','verify.py','inflight.py'}
script=Path(sys.argv[1]);assert script.name in permitted and script.parent in (Path('interval_transition'),Path('discrete_stability'))
env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','MUJOCO_GL':'disable','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
cmd=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(runtime/'plugin')]
for name in ('interval_transition','discrete_stability'):
    cmd+=['--bind',str(root/name),str(root/name)]
cmd+=['--chdir',str(root),'/usr/bin/python3','-ISB',str(root/script)]+sys.argv[2:]
sys.exit(subprocess.run(cmd,env=env,stdin=subprocess.DEVNULL).returncode)
