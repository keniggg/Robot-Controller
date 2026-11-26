"""Prepare immutable native dependencies; launch requires an explicit parent admission and real P2/P3 receipt."""
import ast,os,sys,shutil,subprocess
from pathlib import Path
sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from fcl_inputs import *
platform=HERE/'fcl_platform';nroot=D/'source_fcl'
def prepare():
    files=verify_parent()
    dump(nroot/'frozen_inputs.json',files)
    template=R2/'source_snapshot/cert_platform'
    manifest={l.split('  ',1)[1].lstrip('./'):l[:64] for l in (R2/'SHA256SUMS').read_text().splitlines() if '  ' in l}
    platform.mkdir()
    for p in template.rglob('*'):
        if not p.is_file() or '__pycache__' in p.parts:continue
        assert sha(p)==manifest[p.relative_to(R2).as_posix()]
        q=platform/p.relative_to(template);q.parent.mkdir(exist_ok=True,parents=True)
        if p.name=='experiment_storage.json':
            cfg=read(p)
            for k in ('experiment_root','ros_log_root','maintenance_root','archive_root'):
                cfg['backends']['ssd'][k]=str(D if k=='experiment_root' else nroot)
            dump(q,cfg)
        else:shutil.copyfile(p,q)
    for p in HERE.glob('fcl*.py'):ast.parse(p.read_text())
    dump(nroot/'preparation.json',dict(inputs=len(files),all_parent_hashes_match=True,method_B_rows=LEG,eight_axes=True,
       proposed_requests=7,native_queries_executed_during_preparation=0,requires_current_p2_and_p3=True,contract_handling='reuse typed offline scene and fixed ACM, no issued/expires/contract service'))
def launch():
    receipt=D/'restored_state/restore_receipt.json';x=read(receipt)
    assert x.get('p2_pass') is True and x.get('p3_pass') is True
    filelist=[Path(v['path']) for v in read(nroot/'frozen_inputs.json').values()]
    filelist += [HERE/'fcl_native/native_measured',HERE/'fcl_native/native_measured.cpp',HERE/'fcl_native/build.json']+[p for p in platform.rglob('*') if p.is_file()]+list(HERE.glob('fcl*.py'))+[nroot/'frozen_inputs.json',receipt]
    roster=nroot/'execution_roster.json';dump(roster,dict(canonical_source_sha256={str(p):sha(p) for p in filelist}))
    runtime=nroot/'isolated';env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1');env.pop('PYTHONPATH',None)
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(runtime),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(max(os.sched_getaffinity(0))),'--timeout-sec','180','--',str(HERE/'fcl_probe.py')]
    with (nroot/'launcher.log').open('xb') as f:subprocess.run(cmd,cwd=platform,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=220,check=True)
if __name__=='__main__':
    if sys.argv[1:]==['prepare']:prepare()
    elif sys.argv[1:]==['admitted-source-and-six']:launch()
    else:raise SystemExit('Explicit prepare or future admitted-source-and-six phase required.')

