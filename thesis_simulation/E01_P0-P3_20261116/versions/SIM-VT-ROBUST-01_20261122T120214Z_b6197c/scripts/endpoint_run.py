"""Full original FCL endpoint evidence. Only archived empirical vectors or registered static perturbations."""
import csv,gzip,hashlib,itertools,json,os,sys,subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from endpoint_native import D,P,R,T,EXE,SOURCE,CONF,URDF,SRDF,ASSET,query,rd,sha
import numpy as np
SETS=D/'error_sets/sets.npz';DES=D/'candidate_poses/shortlist.json';CF=D/'collision_analysis/endpoint_protocol.json'
def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def q8(q):return np.column_stack((q,np.tile([-.025,.025],(len(q),1))))
def work():
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    reg=rd(CF);data=rd(DES);source=rd(SOURCE);assert data['source_model_sha256']==source['model_sha256']
    assert sha(SETS)==reg['set_sha256'] and sha(DES)==reg['shortlist_sha256'] and sha(EXE)==reg['executable_sha256']
    with np.load(SETS,allow_pickle=False) as z: E={k:z[k].copy() for k in z.files}
    orig=rd(P/'configs/native_routes_frozen_AB.json')['positions']['A']
    candidates=[('ORIGINAL_A',np.array(orig))]+[(v['name'],np.array(v['q_rad'])) for v in data['candidates']]
    assert len(candidates)==4
    names=['Link7_table','Link8_table','Link7_carton','Link8_carton']
    lo,hi=E['lo'],E['hi'];egrid=np.linspace(-1.,1.,17);rad=np.array(rd(T/'candidate_trajectories/design.json')['rigid_radius_m_per_rad_or_m'][:6]);assert len(rad)==6
    levels=['nominal','historical','registered25','single','corners','J2_signed','J3_signed','J2J3_grid']
    flags={}
    for name,q in candidates:
        dest=out/name;dest.mkdir()
        flags[name]={}
        x2=max(abs(lo[1]),abs(hi[1]));x3=max(abs(lo[2]),abs(hi[2]))
        j2=np.zeros((17,6));j3=j2.copy();j2[:,1]=egrid*x2;j3[:,2]=egrid*x3
        joint=np.array([a+b for a in j2 for b in j3])
        parts=[np.zeros((1,6)),E['e6'],E['sampled'],E['single'],E['corners'],j2,j3,joint]
        sources=[[-1],E['local_step'],E['sampled_steps'],np.arange(12),np.arange(64),np.arange(17),np.arange(17),np.arange(289)]
        assert np.array_equal(E['sampled'],E['e6'][E['sampled_steps']-1])
        all_e=np.vstack(parts);N=len(all_e);states=q8(q+all_e)
        ids=list(itertools.chain.from_iterable(sources));labs=np.repeat(levels,[len(k) for k in parts])
        def inspect(ab):
            a,b=ab
            rows,header=query(states[a:b],receipt=True)
            return a,rows,header
        summaries={k:dict(rows=0,valid=0,out_of_bounds=0,collision=0,contact_pair_counts={},minima={}) for k in levels}
        before=0;witness=None;batch_headers=[]
        with gzip.open(dest/'all_states.csv.gz','wt',encoding='utf8',newline='') as f,ThreadPoolExecutor(max_workers=reg['worker_count']) as pool:
            wr=None
            for a,rows,hdr in pool.map(inspect,[(a,min(a+reg['batch'],N)) for a in range(0,N,reg['batch'])]):
                assert a==before
                if not batch_headers:
                    save(dest/'native_scene_receipt.json',hdr)
                batch_headers.append(dict(first=a,rows=len(rows),wall_s=float(hdr['wall_sec'])))
                for j,raw in enumerate(rows):
                    i=a+j;before+=1
                    e=all_e[i];label=labs[i];idx=int(ids[i]);coll=raw['collision']=='true';bounds=raw['bounds']=='true'
                    row=dict(category=label,error_index=idx,row=i,physical_error_local_step=idx if label in ('registered25','historical') else None,
                        source_step=idx+128 if label in ('registered25','historical') else None,
                        within_six_marginal_box=int(bool(np.all((lo<=e)&(e<=hi)))),J2J3_within_signed_intervals=int(bool(np.all((lo[1:3]<=e[1:3])&(e[1:3]<=hi[1:3])))),
                        within_joint_limits=int(bounds),collision=int(coll),world=float(raw['world']),world_a=raw['world_a'],world_b=raw['world_b'],
                        self=float(raw['self']),self_a=raw['self_a'],self_b=raw['self_b'],contacts=json.dumps(raw['contacts'] or [],separators=(',',':')))
                    row.update({'q'+str(k+1):float(v) for k,v in enumerate(raw['q8_readback'])})
                    row.update({'e'+str(k+1):float(v) for k,v in enumerate(e)})
                    row.update({key:float(raw['pairs'][key]) for key in names})
                    if wr is None:wr=csv.DictWriter(f,row.keys());wr.writeheader()
                    wr.writerow(row)
                    s=summaries[label];s['rows']+=1;s['valid']+=int(bounds and not coll);s['out_of_bounds']+=int(not bounds);s['collision']+=int(coll)
                    for hit in (raw['contacts'] or []):
                        key='/'.join(sorted([hit['a'],hit['b']]));s['contact_pair_counts'][key]=s['contact_pair_counts'].get(key,0)+1
                    for key in ['world','self',*names]:
                        old=s['minima'].get(key)
                        if old is None or row[key]<old['distance_m']:
                            s['minima'][key]=dict(row=i,error_index=idx,distance_m=row[key],dq=e.tolist(),q8=states[i].tolist(),contacts=raw['contacts'] or [],world_pair=[raw['world_a'],raw['world_b']])
                    if witness is None and label in ('historical','corners') and (coll or not bounds):
                        witness=dict(category=label,error_index=idx,dq=e.tolist(),q8=states[i].tolist(),inside_box=bool(np.all((e>=lo)&(e<=hi))),
                                     native_pairs=raw['contacts'],bounds=bounds,world_min_m=row['world'])
        assert before==N
        save(dest/'batch_headers.json',batch_headers)
        if witness:
            assert witness['inside_box']
            result=dict(status='FAIL_COUNTEREXAMPLE',witness=witness,positive_cover=False,positive_leaves=0,unresolved_boxes=None)
        else:
            result=cover(q,lo,hi,rad,reg,dest)
        flags[name]=dict(candidate=name,nominal_q8=states[0].tolist(),rank_source=sha(DES),radius_m=rad.tolist(),total_query_rows=N,
            duplicate_sets_not_independent=True,physical_source_groups=1,forward_integrations=0,category=summaries,box=result)
        save(dest/'endpoint_summary.json',flags[name]);print(name,{k:[x['valid'],x['rows']] for k,x in summaries.items()},result['status'],flush=True)
    save(out/'all_summary.json',flags)
def cover(q,lo,hi,rad,reg,dest):
    from xml.etree import ElementTree as ET
    xml=ET.parse(R/'models/frozen_scene/model.xml')
    bounds=np.array([[float(v) for v in xml.find(".//joint[@name='Joint%d']"%i).get('range').split()] for i in range(1,7)])
    if not np.all((q+lo>=bounds[:,0])&(q+hi<=bounds[:,1])):return dict(status='FAIL_CORNER_LIMIT',positive_cover=False)
    todo=[(lo.copy(),hi.copy(),0)];records=[];unresolved=0;positive=0;valid_world=[];valid_self=[]
    while todo and len(records)<reg['cover_query_limit']:
        batch=todo[:min(700,reg['cover_query_limit']-len(records))];todo=todo[len(batch):]
        centers=np.array([(a+b)/2 for a,b,_ in batch]);rows=query(q8(q+centers),detailed=False)
        for (a,b,dep),row,mid in zip(batch,rows,centers):
            if row['collision']=='true' or row['bounds']!='true':
                return dict(status='FAIL_INTERIOR_COUNTEREXAMPLE',positive_cover=False,witness=dict(dq=mid.tolist(),q8=q8((q+mid)[None])[0].tolist(),contacts=row['contacts'],world=row['world']),nodes_evaluated=len(records)+1)
            drad=float(rad@((b-a)/2));lw=float(row['world'])-drad-reg['distance_roundoff_m'];ls=float(row['self'])-2*drad-reg['distance_roundoff_m']
            passed=lw>0 and ls>0
            records.append(dict(depth=dep,box_lo=a.tolist(),box_hi=b.tolist(),center=mid.tolist(),radius_m=drad,world_center=float(row['world']),self_center=float(row['self']),world_lower_m=lw,self_lower_m=ls,passed=passed))
            if passed:positive+=1;valid_world.append(lw);valid_self.append(ls);continue
            if dep>=reg['max_depth']:unresolved+=1;continue
            axis=int(np.argmax((b-a)*rad));al=b.copy();bl=a.copy();al[axis]=mid[axis];bl[axis]=mid[axis]
            todo.extend([(a,al,dep+1),(bl,b,dep+1)])
    unresolved+=len(todo)
    save(dest/'continuous_cells.json',records)
    return dict(status='PASS_FULL_COVER' if not unresolved else 'NOT_CERTIFIED',positive_cover=not unresolved,
                visited_nodes=len(records),positive_leaves=positive,unresolved_boxes=unresolved,
                minimum_proven_world_lower_m=min(valid_world) if valid_world else None,minimum_proven_self_lower_m=min(valid_self) if valid_self else None)
def launch():
    root=D/'scripts/path_platform'
    src=rd(P/'configs/native_roster_frozen_AB.json')['canonical_source_sha256'].copy()
    src.update({str(f.resolve()):sha(f) for f in [Path(__file__),D/'scripts/endpoint_native.py',CF,SETS,DES,EXE,EXE.parent/'build.json',T/'candidate_trajectories/design.json',P/'configs/native_routes_frozen_AB.json']+list(p for p in root.rglob('*') if p.is_file())})
    roster=D/'collision_analysis/endpoint_roster.json';save(roster,{'canonical_source_sha256':src})
    cpus=','.join(map(str,sorted(os.sched_getaffinity(0))[:rd(CF)['worker_count']]))
    command=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(D/'collision_analysis/endpoint_runs'),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',cpus,'--timeout-sec','1500','--',str(Path(__file__).resolve()),'child']
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    with (D/'collision_analysis/endpoint_launch.log').open('xb') as f:subprocess.run(command,cwd=root,env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=1540)
if __name__=='__main__':
    if sys.argv[1]=='freeze':
        save(CF,dict(set_sha256=sha(SETS),shortlist_sha256=sha(DES),executable_sha256=sha(EXE),worker_count=4,batch=800,
            signed_J2_J3_grid_points=17,fingers=[-.025,.025],cover_query_limit=8191,max_depth=16,distance_roundoff_m=1e-8,
            scope='whole-scene read-only FCL with original ACM; capped BFS subdivides largest radius*width; full cover positive requires all world+self split leaves positive',
            table_contact_metric='negative maximum solver-reported depth for the pair (32 contact cap); positive FCL mesh-box shortest distance'))
    elif sys.argv[1]=='launch':launch()
    else:work()

