import os,sys,subprocess
from pathlib import Path
HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parent))
from candidate_planning import *
from concurrent.futures import ThreadPoolExecutor


def batch_fcl(root,label,refs,phases,iv):
    stride=8
    legal_fingers=read(SOURCE)['qpos'][6:8]
    # Include every polynomial breakpoint, all three endpoints, and a bounded uniform temporal grid.
    idx=sorted(set([0,len(refs)-1]+list(range(0,len(refs),stride))+[i[j] for i in iv for j in ('begin_index',)])|{i['begin_index']+i['count'] for i in iv})
    pp=root/label/'geometric_fcl'; pp.mkdir(parents=True,exist_ok=True)
    result=[];checked=0
    def run(k):
        ids=idx[k:k+800];q=refs[ids,:6]
        n=native_obj(pp/('chunk_%04d'%k));r=n.request('actual','verify_references',reference_positions=q.tolist())
        rr=r['reference_checks'];isvalid=lambda v:v is True or v=='true'
        for j,w in enumerate(rr):
            assert np.array_equal(np.asarray(w['positions'],float),q[j])
        return [(id,w) for id,w in zip(ids,rr)],isvalid(r['verified'])
    with ThreadPoolExecutor(max_workers=4) as pool: blocks=list(pool.map(run,range(0,len(idx),800)))
    for rows,ok in blocks: result.extend(rows)
    bad=[(k,row) for k,row in result if row['valid']!='true']
    runs=[(k,float(row['world_distance_m']),float(row['self_distance_m']),row['world_pair_1'],row['world_pair_2']) for k,row in result if row['valid']=='true']
    cols=('ref_index','world_m','self_m','world_a','world_b')
    with (pp/'distances.csv').open('x') as file:
        w=csv.writer(file);w.writerow(cols);w.writerows(runs)
    if bad or not all(k[1] for k in blocks):return dict(passed=False,rejection=bad,n=len(result))
    assert len(result)==len(idx)
    v=np.max([i['vmax'] for i in iv],axis=0);r=fresh_inputs()[1][:6]
    h=float(np.max(np.diff(idx)))*DT/2
    nominal=float(min(x[1] for x in runs)); low=nominal-float(v@r)*h-1e-8
    snom=float(min(x[2] for x in runs)); lows=snom-2*float(v@r)*h-1e-8
    m=min(runs,key=lambda u:u[1])
    return dict(passed=low>0 and lows>0,discrete_passed=True,rows=len(refs),n_native=len(idx),nominal=nominal,nominal_self=snom,world_lower=low,self_lower=lows,
        fcl_world_min_reference_index=int(m[0]),closest_pair=list(m[3:]),halftime_us=int(round(h*1e6)),geo_sampling_motion_m=float(v@r)*h,native_finger_value=legal_fingers)


def runchild(mode):
    assert os.environ['INTEGRATED_SANDBOX']=='1'; out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if mode=='plan':
        nominal_plan(out);stop_check(out)
    elif mode=='nominal':
        allplans=read(OUT/'plan/native_path_planning.json');v={}
        for label,rr in allplans.items():
            if not rr['passed']:
                v[label]=rr;continue
            p=out/label;p.mkdir()
            q,ph,intervals=make_packet(label,rr)
            with (p/'candidate.npz').open('xb') as f:np.savez_compressed(f,ref=q,phase=ph)
            save(p/'segments.json',intervals)
            v[label]=batch_fcl(out,label,q,ph,intervals)
            save(p/'nominal_status.json',v[label])
        save(out/'all_nominal.json',v)
    else:
        from candidate_envelope import run_envelope
        run_envelope(out)


def launch(mode):
    actual_work=ROOT/'source_snapshot/route_platform'
    roster=read(OLD/'configs/native_roster_frozen_AB.json')['canonical_source_sha256']
    deps=[p for p in actual_work.rglob('*') if p.is_file()]+[HERE,HERE.parent/'candidate_planning.py',OUT/'design.json',OUT/'error_bounds.json',OUT/'stop_source.json',DIAG,ORIG,FCL,SPEC]
    if mode=='nominal':deps+=[OUT/'plan/native_path_planning.json']
    if mode=='envelope':
        deps += [HERE.parent/'candidate_envelope.py',OUT/'nominal/all_nominal.json']
        deps += list((OUT/'nominal').glob('*/candidate.npz'))
    roster.update({str(x.resolve()):sha(x) for x in deps})
    manifest=ROOT/'configs'/('candidate_roster_r3_'+mode+'.json')
    save(manifest,dict(canonical_source_sha256=roster))
    ids=sorted(os.sched_getaffinity(0))[:min(6,len(os.sched_getaffinity(0)))]
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(OUT/mode),'--source-manifest',str(manifest),'--storage-backend','ssd','--cpus',','.join(map(str,ids)),'--timeout-sec','900','--',str(HERE),'child',mode]
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'};env.pop('PYTHONPATH',None)
    with (OUT/('launch_r3_'+mode+'.json')).open('xb') as f: subprocess.run(cmd,cwd=actual_work,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=920,check=True)

if __name__=='__main__':
    if sys.argv[1]=='launch':launch(sys.argv[2])
    elif sys.argv[1]=='child':runchild(sys.argv[2])

