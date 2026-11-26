"""Resolve the launcher's own hash entry against the original working directory; keep the sample plan intact."""
import hashlib,json,os,subprocess,sys
from pathlib import Path
here=Path(__file__).resolve().parent
src=here/'native_roster.json'
r=json.loads(src.read_text())['canonical_source_sha256']
rows={str((here.parent/Path(k)).resolve()):h for k,h in r.items()}
for name,h in rows.items():assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==h
assert len(rows)==len(r) and not (here/'native_static_run').exists()
out=here/'native_roster_absolute.json'
with out.open('x') as f:json.dump({'canonical_source_sha256':rows},f,indent=1)
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1');env.pop('PYTHONPATH',None)
cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(here/'native_static_run'),'--source-manifest',str(out),'--storage-backend','ssd','--cpus',str(max(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(here/'native_sample.py')]
with (here/'native_launch_absolute.log').open('xb') as f:subprocess.run(cmd,cwd=here/'native_platform',env=env,stdout=f,stderr=subprocess.STDOUT,timeout=155,check=True)
