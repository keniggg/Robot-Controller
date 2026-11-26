"""Run full warm-range queries using the same isolation as the frozen native study."""
from base import *
import subprocess,sys
empty=C/'interval_transition/empty'
lock=E.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
plugin=Path(get(lock)['inputs']['runtime___init__.py']['path']).parent/'plugin'
cmd=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(plugin),'--bind',str(T),str(T),'--chdir',str(T),'/usr/bin/python3','-ISB',str(T/'warm_slices.py')]
sys.exit(subprocess.run(cmd,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','MUJOCO_GL':'disable','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},stdin=subprocess.DEVNULL).returncode)
