"""Read-only frozen inputs and one writable numerical output directory, no devices, network or ROS."""
from io06e import *
import subprocess,sys
purpose=sys.argv[1];assert purpose in ['export','critical_witness','warm_fiber_extended','binary_tile','newton_local','near_stationary','assess_exit']
old=V/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
lock=get(old/'restore_design/locked_inputs.json')['inputs']
plugin=Path(lock['runtime___init__.py']['path']).parent/'plugin';empty=V/N['C']/'interval_transition/empty';work=R/'nonlinear_invariance'
args=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(plugin),'--bind',str(work),str(work),'--chdir',str(work),'/usr/bin/python3','-ISB',str(work/(purpose+'.py'))]
sys.exit(subprocess.run(args,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','MUJOCO_GL':'disable','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},stdin=subprocess.DEVNULL).returncode)
