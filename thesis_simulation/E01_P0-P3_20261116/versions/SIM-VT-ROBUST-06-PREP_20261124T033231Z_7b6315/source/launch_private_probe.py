"""Launch the read-only bench inspection; never launches a control worker."""
import hashlib, json, os, subprocess, sys, tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
PARENTS = ROOT.parent
LOCK = PARENTS/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
def main():
    mode = sys.argv[1:] or ['private_probe']
    if mode not in (['private_probe'],['bench_wiring_probe']):
        raise ValueError('only the static probes are supported')
    output = Path(tempfile.mkdtemp(prefix='probe_', dir=ROOT/'isolation'))
    empty = output/'empty'
    empty.mkdir()
    runtime = Path(json.loads(LOCK.read_bytes())['inputs']['runtime___init__.py']['path']).parent
    env = dict(PATH='/usr/bin:/bin', LANG='C.UTF-8', LC_ALL='C.UTF-8', MUJOCO_GL='disable',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', INTEGRATED_SANDBOX='1',
               INTEGRATED_HOST_NET_NS=os.readlink('/proc/self/ns/net'), SIMULATION_VALIDATION_OUTPUT=str(output))
    env.update({'HOST_NS_'+n:os.readlink('/proc/self/ns/'+n) for n in ('net','pid','mnt')})
    cmd = ['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--cap-drop','ALL',
           '--ro-bind','/','/','--ro-bind',str(PARENTS),str(PARENTS),'--dev','/dev','--proc','/proc',
           '--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run',
           '--ro-bind',str(empty),str(runtime/'plugin'),'--bind',str(output),str(output),'--chdir',str(output),
           '/usr/bin/python3','-I','-B','-S',str(ROOT/'source'/(mode[0]+'.py'))]
    (output/'launch.json').write_text(json.dumps(dict(argv=cmd,env=env,close_fds=True,source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in list((ROOT/'source').glob('*.py'))+[ROOT/'geometry/fcl_bench_static',ROOT/'geometry/fcl_static.cpp',ROOT/'models/stop_bench/model.xml',ROOT/'models/stop_bench/scene_contract.json']}),indent=2))
    with (output/'child.log').open('xb') as log:
        proc = subprocess.run(cmd,env=env,close_fds=True,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,timeout=90)
    (output/'exit.json').write_text(json.dumps(dict(returncode=proc.returncode,output=output.name)))
    print(output, proc.returncode)
    return proc.returncode
if __name__=='__main__':
    sys.exit(main())
