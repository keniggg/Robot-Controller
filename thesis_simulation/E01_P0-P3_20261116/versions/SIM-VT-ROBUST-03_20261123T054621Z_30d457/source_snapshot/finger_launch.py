"""Install the archived offline isolation runner into this version and query only the archived q8."""
import hashlib,json,os,shutil,subprocess,sys
from pathlib import Path
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parents[1];sys.path.insert(0,str(D/'source_snapshot'))
from finger_checks import *
def main():
    p0=read(D/'scene_identity/receipt.json');assert p0.get('passed') and p0.get('p0')
    template=R2/'source_snapshot/cert_platform'
    platform=D/'source_snapshot/finger_platform';platform.mkdir()
    native=D/'native_fcl';roster=native/'source_only_roster.json'
    manifest={line.split('  ',1)[1].lstrip('./'):line[:64] for line in (R2/'SHA256SUMS').read_text().splitlines() if '  ' in line}
    for p in template.rglob('*'):
        if not p.is_file() or '__pycache__' in p.parts:continue
        assert sha(p)==manifest[p.relative_to(R2).as_posix()]
        q=platform/p.relative_to(template);q.parent.mkdir(parents=True,exist_ok=True)
        if p.name=='experiment_storage.json':
            config=read(p)
            for k in ('experiment_root','archive_root','ros_log_root','maintenance_root'):config['backends']['ssd'][k]=str(D if k=='experiment_root' else native)
            dump(q,config)
        else:shutil.copyfile(p,q)
    files=[Path(v['path']) for v in read(D/'finger_audit/input_hashes.json').values()]
    mainfile=D/'source_snapshot/finger_origin_query.py'
    files+=list(p for p in platform.rglob('*') if p.is_file())+[mainfile,D/'source_snapshot/finger_checks.py',Path(__file__).resolve(),D/'finger_audit/input_hashes.json',D/'scene_identity/receipt.json']
    dump(roster,{'canonical_source_sha256':{str(p):sha(p) for p in files}})
    runtime=native/'isolated';env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1');env.pop('PYTHONPATH',None)
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(runtime),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(max(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(mainfile)]
    with (native/'launcher.log').open('xb') as f:subprocess.run(cmd,cwd=platform,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=160,check=True)
if __name__=='__main__':main()

