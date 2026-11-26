"""Static proof in private namespaces, model/input tree read-only."""
import os,sys,json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
parent=root.parent/"SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04"
locked=json.loads((parent/"restore_design/locked_inputs.json").read_bytes())["inputs"]
plugin=Path(locked["runtime___init__.py"]["path"]).parent/"plugin"
empty=root/"interval_transition/empty"
assert empty.is_dir() and not list(empty.iterdir())
out=root/"stop_reachable_sets"
cmd=["/usr/bin/bwrap","--unshare-all","--die-with-parent","--new-session","--cap-drop","ALL","--ro-bind","/","/",
     "--dev","/dev","--proc","/proc","--tmpfs","/tmp","--tmpfs","/var/tmp","--ro-bind",str(empty),"/sys","--ro-bind",str(empty),"/run",
     "--ro-bind",str(empty),str(plugin),"--bind",str(out),str(out),"--chdir",str(out),"/usr/bin/python3","-ISB",str(out/"fixed_reference_orbit.py")]
sys.exit(subprocess.run(cmd,env={"PATH":"/usr/bin:/bin","LANG":"C.UTF-8","MUJOCO_GL":"disable","OPENBLAS_NUM_THREADS":"1","OMP_NUM_THREADS":"1"},stdin=subprocess.DEVNULL).returncode)
