"""Restart only an incomplete isolated static job using its verified frozen inputs."""
import argparse,json,os,subprocess,sys
from pathlib import Path
from native_readback import D,P,read,sha
parser=argparse.ArgumentParser()
parser.add_argument('kind',choices=['primary','multisource','tail'])
parser.add_argument('run_name')
opts=parser.parse_args()
prefix='static_'+opts.kind
inputs=P/(prefix+'_inputs.npz')
manifest=P/(prefix+'_roster.json')
roster=read(manifest)['canonical_source_sha256']
assert all(sha(path)==digest for path,digest in roster.items())
assert roster[str(inputs)]==sha(inputs)
out=P/opts.run_name
assert not out.exists() and out.parent==P and opts.run_name.startswith('native_')
env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
env.pop('PYTHONPATH',None)
cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(out),'--source-manifest',str(manifest),'--storage-backend','ssd','--cpus',','.join(map(str,sorted(os.sched_getaffinity(0))[-3:])),'--timeout-sec','650','--',str(P/'native_readback.py'),'child',str(inputs)]
with (P/(opts.run_name+'_launch.log')).open('xb') as f:
    subprocess.run(cmd,env=env,cwd=P/'static_platform',stdout=f,stderr=subprocess.STDOUT,timeout=680,check=True)
