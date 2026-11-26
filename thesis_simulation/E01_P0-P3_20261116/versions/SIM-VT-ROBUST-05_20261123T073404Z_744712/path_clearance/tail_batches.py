"""Split previously frozen low-bound cases. Each isolated run commits one independent completion receipt."""
import argparse,sys,os,subprocess
import numpy as np
from historical_margin import *

def prep():
    pool=np.load(P/'static_tail_inputs.npz'); allq=pool['q8']
    original={q.tobytes():j for j,q in enumerate(allq)}
    priority=np.full(len(allq),np.inf);ref=np.load(checked(T,'candidate_paths/B/trajectory.npz'))['ref']
    mdata=np.load(P/'stepwise_transfer.npz');lim=read(P/'tail_protocol.json')['fixed_trigger_m']
    for p in sorted((D/'raw_index').glob('*.npz')):
        e=np.load(p)['e8'];tag=p.stem
        for seg in SEG:
            for mode in ('source_clock','restart','align_end'):
                k=tag+'_'+seg+'_'+mode
                if k not in mdata.files:continue
                a=mdata[k];mn=np.min(a[:,2:],axis=1);keep=mn<=lim
                idx=a[keep,0].astype(int);h=a[keep,1].astype(int)-1
                for arm in (True,False):
                    d=e[h].copy()
                    if arm:d[:,6:]=0.
                    for q,severity in zip(ref[idx]+d,mn[keep]):
                        j=original.get(q.tobytes())
                        if j is not None and severity<priority[j]:priority[j]=severity
    assert np.isfinite(priority).all()
    ids=np.argsort(priority,kind='stable')
    number_critical=int((priority<=0).sum()); chunks=[ids[:number_critical]]
    for offset in range(number_critical,len(ids),11000):chunks.append(ids[offset:offset+11000])
    assert np.array_equal(np.sort(np.concatenate(chunks)),np.arange(len(ids)))
    roster0=read(P/'static_tail_roster.json')['canonical_source_sha256']; batches=[]
    for batch,select in enumerate(chunks):
        kind='tail_%02d'%batch;path=P/('static_'+kind+'_inputs.npz')
        np.savez_compressed(path,q8=allq[select],stage=np.full(len(select),kind),variant=np.full(len(select),'matched_q8'),row=select,
            old_formal_local_step=np.full(len(select),-1))
        roster=dict(roster0);roster[str(path)]=sha(path);roster[str(Path(__file__).resolve())]=sha(Path(__file__).resolve())
        save(P/('static_'+kind+'_roster.json'),{'canonical_source_sha256':roster})
        batches.append(dict(batch=batch,kind=kind,directory='native_'+kind,n=len(select),lowest_lower_mm=float(priority[select].min()*1000),
            max_lower_mm=float(priority[select].max()*1000),input_sha=sha(path)))
    save(P/'tail_batch_plan.json',{'complete_static_tail_input_sha':sha(P/'static_tail_inputs.npz'),'unique':len(allq),'coverage_order':'both variants; nonpositive initial screening first, then ascending initial lower value','batches':batches})
    print([(x['kind'],x['n']) for x in batches],flush=True)
def run(index):
    r=read(P/'tail_batch_plan.json')['batches'][index];kind=r['kind']
    path=P/('static_'+kind+'_inputs.npz');manifest=P/('static_'+kind+'_roster.json')
    for f,h in read(manifest)['canonical_source_sha256'].items():assert sha(f)==h
    assert sha(path)==r['input_sha']
    name=r['directory'];out=P/name;assert not out.exists()
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
    env.pop('PYTHONPATH',None)
    cpus=sorted(os.sched_getaffinity(0))[-3:]
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(out),'--source-manifest',str(manifest),'--storage-backend','ssd','--cpus',','.join(map(str,cpus)),'--timeout-sec','270','--',str(P/'native_readback.py'),'child',str(path)]
    with (P/(name+'_launch.log')).open('xb') as f:subprocess.run(cmd,env=env,cwd=P/'static_platform',stdout=f,stderr=subprocess.STDOUT,timeout=290,check=True)
    assert read(out/'isolation_result.json')['passed'] and read(out/'counts.json')['raw_queries']==r['n']
    print('verified',name,r['n'],flush=True)
if __name__=='__main__':
    if sys.argv[1]=='prepare':prep()
    else:
        for arg in sys.argv[1:]:run(int(arg))
