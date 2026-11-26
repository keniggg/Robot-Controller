"""Actual FCL of nominal samples and complete error probes on common fixed states."""
import csv,gzip,json,os,sys,hashlib
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
DIR=Path(__file__).resolve().parent;sys.path.insert(0,str(DIR))
from path_plan import ROOT,ACT,OUT,SOURCE,read,ref,save,sha,launch
from endpoint_native import query,EXE
S=ROOT/'error_sets/sets.npz'
FIELDS=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
RAD=np.array(read(ACT/'plans/fcl_frozen_AB/route_summary.json')['joint_radii_upper_m'])
def encode(rows):
    distances=[];contacts=[];keys=[];bounds=[]
    for i,r in enumerate(rows):
        bounds.append(r['bounds']=='true')
        keys.append([r['world_a']+'/'+r['world_b'],r['self_a']+'/'+r['self_b']])
        distances.append([float(r['world']),float(r['self'])]+[float(r['pairs'][f]) for f in FIELDS[2:]])
        c=r['contacts'] or []
        contacts.append(None if not c else [(s['a'],s['b'],float(s['depth'])) for s in c])
    return np.array(distances),keys,np.array(bounds,dtype=bool),contacts

def query_many(q,jobs=2):
    q=np.array(q,dtype=np.float64)
    assert q.ndim==2 and q.shape[1]==8
    offsets=list(range(0,len(q),800))
    def fetch(k):return encode(query(q[k:k+800],True))
    with ThreadPoolExecutor(min(jobs,len(offsets))) as pool:data=list(pool.map(fetch,offsets))
    return np.vstack([a[0] for a in data]),sum((a[1] for a in data),[]),np.concatenate([a[2] for a in data]),sum((a[3] for a in data),[])
def trace_q6(q):return np.column_stack((q,np.tile([-.025,.025],(len(q),1))))
def dump_raw(out,prefix,q,result,extra):
    dist,keys,bd,cs=result
    codes,inv=np.unique(np.array(keys),return_inverse=True)
    with (out/(prefix+'.npz')).open('xb') as f:
        np.savez_compressed(f,q8=q,distance_m=dist,distance_fields=FIELDS,nearest_pairs=codes,nearest_lookup=inv.reshape(len(q),2),joint_bounds=bd,**extra)
    with gzip.open(out/(prefix+'_contacts.jsonl.gz'),'wt') as f:
        for i,c in enumerate(cs):
            if c:f.write(json.dumps(dict(index=i,contacts=c))+'\n')
    return dist,bd,cs
def nominal(out,label):
    folder=OUT/('path_'+label); assert read(folder/'isolation_result.json')['passed']
    conf=read(folder/'receipt.json');f=folder/'offline_reference.npz'
    assert conf['sha256']==sha(f)
    with np.load(f,allow_pickle=False) as x:q=x['q8'];phase=x['phase'];t=x['time_s']
    unique,first,idx=np.unique(q,axis=0,return_index=True,return_inverse=True)
    val=query_many(unique)
    d,bd,cs=dump_raw(out,'nominal_unique',unique,val,dict(first_ref_index=first))
    metrics=d[idx];arg=metrics.argmin(0)
    vel=np.max([i['vmax'] for i in read(folder/'segments.json')],axis=0);half=float(RAD@vel)*.001
    np.savez_compressed(out/'nominal_each_2ms.npz',reference_index=np.arange(len(q)),phase=phase,elapsed_s=t,unique_query_index=idx,distance_m=metrics,fields=FIELDS,within_bounds=bd[idx])
    receipt=dict(rows=len(q),unique_queries=len(unique),all_time_rows_resolved=True,native_collisions=int(sum(x is not None for x in cs)),all_joint_limits=bool(np.all(bd)),reference=ref(f),direct_npz=ref(out/'nominal_unique.npz'),nominal_per_field_min_m=metrics.min(0).tolist(),nominal_per_field_argmin_index=arg.tolist(),global_halfstep_motion_bound_m=half,nominal_continuous_lower_m=(metrics.min(0)-half*np.array([1,2,1,1,1,1])-1e-8).tolist(),q_bounds_after_finger_fix=[-.025,.025])
    save(out/'nominal_grid.json',receipt)
def common(out):
    src=read(SOURCE);cfg=read(ROOT/'configs/path_original_r2.json')
    with np.load(S) as x:E=x['e6'];single=x['single'];box=x['corners']; local=x['local_step']
    pe=np.vstack([np.zeros(6),E,single,box])
    result={}
    for role,q in [('source_control',src['ctrl'][:6]),('settled_arm',src['qpos'][:6]),('B',cfg['B'])]:
        qs=trace_q6(np.array(q)+pe); v=query_many(qs,3)
        dist,bd,cs=dump_raw(out,role,qs,v,dict())
        rec={}
        for group,i,j in [('nominal',0,1),('empirical',1,1+len(E)),('single',1+len(E),1+len(E)+12),('box_corners',1+len(E)+12,len(pe))]:
            vals=dist[i:j];worst=np.argmin(vals,0)
            rec[group]=dict(n=j-i,min_m=vals.min(0).tolist(),argmin_local_index=worst.tolist(),physical_error_source_step=[int(local[k]) if group=='empirical' else None for k in worst],limit_violations=int((~bd[i:j]).sum()),collisions=sum(x is not None for x in cs[i:j]))
        result[role]=rec
        save(out/(role+'_summary.json'),rec)
    save(out/'common_result.json',result)
if __name__=='__main__':
    mode,label=sys.argv[1:3]; self=Path(__file__).resolve()
    if mode=='launch':
        deps=[Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984/source_snapshot/candidate_planning.py'),DIR/'endpoint_native.py',EXE,S,DIR/'path_plan.py']
        if label!='common':deps+=[OUT/('path_'+label)/'offline_reference.npz',OUT/('path_'+label)/'receipt.json',OUT/('path_'+label)/'segments.json']
        launch('path_grid2',label,self,deps)
    elif mode=='child':
        assert os.environ['INTEGRATED_SANDBOX']=='1';out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        if label=='common':common(out)
        else:nominal(out,label)

