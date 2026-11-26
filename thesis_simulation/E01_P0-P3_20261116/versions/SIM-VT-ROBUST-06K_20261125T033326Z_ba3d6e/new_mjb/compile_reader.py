"""Prepare only an object file. Never load MuJoCo, create data or run the reader."""
import subprocess, hashlib, json
from pathlib import Path
D=Path(__file__).resolve().parent
versions=D.parents[1]
include=(versions/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco/include')
args=['/usr/bin/gcc-9','-std=c11','-Wall','-Wextra','-Werror','-fPIC','-O2','-I',str(include),'-c',str(D/'model_fields.c'),'-o',str(D/'model_fields.o')]
result=subprocess.run(args,capture_output=True,text=True)
if result.returncode:
    raise RuntimeError(result.stderr)
obj=D/'model_fields.o'
imports=subprocess.check_output(['nm','-u',str(obj)],text=True).splitlines()
mj_symbols=sorted(x.split()[-1] for x in imports if x.split()[-1].startswith('mj'))
assert mj_symbols==['mj_id2name','mj_version']
def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
with (D/'reader_implementation.json').open('x') as f:
    json.dump({'scope':'compile only, extracted no model fields','object_sha256':sha(obj),'source_sha256':sha(D/'model_fields.c'),
               'compiler_sha256':sha(args[0]),'commands':[args],'mj_symbols':mj_symbols,
               'object_executions':0,'model_loads':0,'step_calls':0},f,indent=2)
