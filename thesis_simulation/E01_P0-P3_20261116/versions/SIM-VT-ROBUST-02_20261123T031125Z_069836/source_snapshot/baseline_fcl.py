"""One isolated FCL request for two classes of original path witnesses, plus nominal A and B."""
import os,sys,subprocess,shutil
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from baseline_io import D,R,C,L,PATH,GR,rd,save,sha,verified,Path
import numpy as np

def prepare():
    retry=(D/"collision_analysis/baseline_native/isolation_result.json").exists()
    tag="_import_r2" if retry else ""
    cfg=verified(); dst=D/'source_snapshot/baseline_platform';src=R/'scripts/path_platform'
    if not dst.exists():shutil.copytree(src,dst)
    storage=dst/'.runtime/experiment_storage.json';v=rd(storage);entry=v['backends']['ssd']
    for key in ('experiment_root','archive_root','ros_log_root','maintenance_root'):
        entry[key]=str(D if key=='experiment_root' else D/'collision_analysis')
    storage.write_text(__import__('json').dumps(v,indent=2)+'\n')
    deps=rd(R/'collision_analysis/endpoint_roster.json')['canonical_source_sha256']
    deps.update({str(p.resolve()):sha(p) for p in list(dst.rglob('*'))+[Path(__file__),D/'source_snapshot/baseline_io.py',D/'configs/frozen_sources_baseline.json'] if p.is_file()})
    deps.update({p:v['sha256'] for p,v in cfg['items'].items()})
    save(D/('configs/frozen_sources_fcl_roster'+tag+'.json'),{'canonical_source_sha256':deps})
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(D/('collision_analysis/baseline_native'+tag)),'--source-manifest',str(D/('configs/frozen_sources_fcl_roster'+tag+'.json')),'--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','90','--',str(Path(__file__).resolve()),'child']
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'};env.pop('PYTHONPATH',None)
    with (D/('collision_analysis/baseline_native_launch'+tag+'.log')).open('xb') as f:subprocess.run(cmd,cwd=dst,env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
def native():
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    sys.path.insert(0,str(R/'scripts'))
    from endpoint_native import query
    E=np.load(R/'error_sets/sets.npz');q=np.load(PATH/'offline_reference.npz')['q8']
    orig=rd(GR/'summary.json');requests=[]
    for kind in ['corners','joint_box']:
        f=orig['results'][kind]['fcl_collision_witness'];i=f['reference_index'];e=np.array(f['delta_rad'])
        with np.load(GR/('probe_'+kind+'.npz')) as z:
            k=int(np.argmin(z['distance_m'][:,0]))
            deep=z['center_time_index'][k];deep_q=z['q8'][k]
            g=int(z['delta_group'][k]);ip=int(np.where(z['center_time_index']==deep)[0][0]);assert g==k-ip
            lo=z['distance_m'][k,0]
            at=int(np.where((z['center_time_index']==i)&(z['delta_group']==f['error_id']))[0][0])
            assert np.array_equal(z['q8'][at],f['q8'])
            offset=E['corners'][g] if kind=='corners' else e
            for tag,index,qs,dq,dep,ident in [('first',i,f['q8'],e,-f['contacts'][0][2],f['error_id']),('deepest',int(deep),deep_q,offset,lo,g)]:
                assert np.array_equal(np.r_[q[index,:6]+dq,[-.025,.025]],qs)
                assert (E['lo']<=dq).all() and (dq<=E['hi']).all()
                requests.append(dict(role=tag,kind=kind,index=index,error_index=int(ident),q8=list(qs),dq=list(dq),archived_m=dep,vector_is_observed=bool(np.any(np.all(E['e6']==dq,axis=1)))))
    for name in ['hold_A','hold_B']:
        phase=np.load(PATH/'offline_reference.npz')['phase'];i=int(np.flatnonzero(phase==name)[0]);requests.append(dict(role='nominal',kind=name,index=i,q8=q[i].tolist()))
    rows,head=query([r['q8'] for r in requests],receipt=True)
    assert head['mujoco_model_sha256']==rd(R/'models/scene_semantics.json')['mujoco_model_hash']
    assert head['collision_acm_after']==rd(R/'models/scene_semantics.json')['source_acm_after']
    for req,row in zip(requests,rows):
        req['native']=row
        if req['role']!='nominal':
            assert row['collision']=='true' and abs(float(row['world'])-req['archived_m'])<1e-11
            assert {row['world_a'],row['world_b']}=={'Link8','diagnostic_target'}
        else:assert row['collision']=='false'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    save(out/'replayed.json',dict(native_processes=1,rows=requests,scene_and_acm=head,integrations=0,dispatches=0))
if __name__=='__main__':native() if sys.argv[-1]=='child' else prepare()

