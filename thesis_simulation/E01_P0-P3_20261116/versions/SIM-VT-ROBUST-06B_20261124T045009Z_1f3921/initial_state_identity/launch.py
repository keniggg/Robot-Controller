"""Isolate a readback child; writable mount limited to one empty output folder."""
import hashlib, json, os, subprocess, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT.parent
HERE=ROOT/'initial_state_identity'
def main():
    out=HERE/'readback'
    out.mkdir()
    empty=out/'empty'; empty.mkdir()
    a=BASE/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
    lock=BASE/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
    runtime=Path(json.loads(lock.read_bytes())['inputs']['runtime___init__.py']['path']).parent
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',LC_ALL='C.UTF-8',MUJOCO_GL='disable',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',INTEGRATED_SANDBOX='1',INTEGRATED_HOST_NET_NS=os.readlink('/proc/self/ns/net'),SIMULATION_VALIDATION_OUTPUT=str(out))
    env.update({'HOST_NS_'+n:os.readlink('/proc/self/ns/'+n) for n in ('net','pid','mnt')})
    cmd=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--cap-drop','ALL','--ro-bind','/','/','--ro-bind',str(BASE),str(BASE),'--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(runtime/'plugin'),'--bind',str(out),str(out),'--chdir',str(out),'/usr/bin/python3','-I','-B','-S',str(HERE/'restore_probe.py')]
    def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
    (out/'launch.json').write_text(json.dumps(dict(args=cmd,child_env=env,pre_registered={p.name:sha(p) for p in (HERE/'launch.py',HERE/'protocol.json',HERE/'restore_probe.py')},original_launcher=sha(a/'admission/launch_local_start.py')),indent=2))
    with (out/'child.log').open('xb') as log:
        run=subprocess.run(cmd,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,timeout=90,close_fds=True)
    (out/'exit.json').write_text(json.dumps({'returncode':run.returncode}))
    print(run.returncode)
    return run.returncode
if __name__=='__main__':sys.exit(main())
