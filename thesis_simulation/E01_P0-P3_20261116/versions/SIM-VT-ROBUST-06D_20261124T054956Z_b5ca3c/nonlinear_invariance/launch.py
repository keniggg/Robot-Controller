from pathlib import Path
import subprocess,os,sys,json
from common import *
a=D.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
locked=read(a/'restore_design/locked_inputs.json')['inputs']; plugin=Path(locked['runtime___init__.py']['path']).parent/'plugin'
empty=C/'interval_transition/empty'
purpose=sys.argv[1];assert purpose in ['native_probes','cycle','polish','extend','real_enclosure','reconstruct']
args=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(plugin),'--bind',str(N),str(N),'--chdir',str(N),'/usr/bin/python3','-ISB',str(N/(purpose+'.py'))]
sys.exit(subprocess.run(args,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','MUJOCO_GL':'disable','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},stdin=subprocess.DEVNULL).returncode)
