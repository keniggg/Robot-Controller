"""FK/FCL proof over a closed path-progress interval and a signed six-axis error domain."""
import csv,gzip,itertools,math,os,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from cert_native import *
from cert_stations import DESIGN

def error_region(category):
    with np.load(SETS) as x:
        E=x['e6'];steps=x['local_step'];lo=x['lo'];hi=x['hi'];single=x['single'];corn=x['corners'];sample=x['sampled'];sample_steps=x['sampled_steps']
    known=np.array(read(BASECERT/'joint_box_receipt.json')['fcl_collision_witness']['delta_rad'])
    assert len(E)==22835 and np.array_equal(E.min(0),lo) and np.array_equal(E.max(0),hi)
    assert np.all(corn>=lo) and np.all(corn<=hi) and np.all(known>=lo) and np.all(known<=hi)
    arr,ids=(E,steps) if category=='empirical' else (sample,sample_steps) if category=='registered25' else (single,np.arange(len(single))) if category=='single' else (corn,np.arange(len(corn))) if category=='corners' else (known[None,:],[-1]) if category=='known_interior' else (np.zeros((1,6)),[-1])
    regions=[]
    def add(lo,hi,center,rad,mass,label,indices=None):
        regions.append(dict(lo=np.array(lo),hi=np.array(hi),center=np.array(center),rad=float(rad),mass=float(mass),label=int(label),idx=indices))
        return len(regions)-1
    if category=='signed_box':
        roots=[add(lo,hi,(lo+hi)/2,float((hi-lo)@RAD/2),1.,-1)]
    elif category=='empirical':
        count=16;c=[int(np.argmax(abs(E)@RAD))];best=np.full(len(E),np.inf);member=np.zeros(len(E),int)
        for i in range(count):
            v=abs(E-E[c[i]])@RAD;n=v<best;member[n]=i;best=np.minimum(best,v)
            if i<count-1:c.append(int(np.argmax(best)))
        roots=[]
        for i,ei in enumerate(c):
            sel=np.flatnonzero(member==i);roots.append(add(arr[sel].min(0),arr[sel].max(0),arr[ei],best[sel].max(),len(sel)/len(arr),ids[ei],sel))
        assert sum(len(regions[k]['idx']) for k in roots)==len(E)
    else:
        roots=[add(e,e,e,0,1/len(arr),ids[k],np.array([k])) for k,e in enumerate(arr)]
    children={}
    def split_id(i):
        if i in children:return children[i]
        r=regions[i];lo,hi=r['lo'],r['hi'];j=int(np.argmax((hi-lo)*RAD))
        if category=='signed_box':
            left=hi.copy();right=lo.copy();left[j]=right[j]=(hi[j]+lo[j])/2
            child=[add(a,b,(a+b)/2,(b-a)@RAD/2,r['mass']/2,-1) for a,b in [(lo,left),(right,hi)]]
        elif category=='empirical':
            sel=r['idx'];split=sel[np.argsort(arr[sel,j],kind='stable')];n=len(sel)//2;assert n
            child=[]
            for ss in (split[:n],split[n:]):
                a=arr[ss].min(0);b=arr[ss].max(0);k=ss[np.argmin(abs(arr[ss]-(a+b)/2)@RAD)]
                child.append(add(a,b,arr[k],np.max(abs(arr[ss]-arr[k])@RAD),len(ss)/len(arr),ids[k],ss))
        else:raise ValueError('cannot split a single exact state')
        children[i]=tuple(child);return children[i]
    return roots,regions,split_id,children

def verify_category(root,name,category,points,names,T,cache):
    out=root/category;out.mkdir()
    roots,regions,split,children=error_region(category)
    dq=np.diff(points,axis=0);travel=abs(dq)@RAD
    # This additional 1 ms maximum motion allowance is conservative. All geometric path points are already covered.
    half=travel*1.875/np.array(T)*.001
    qpos=[]
    for k,(a,b) in enumerate(zip(points,points[1:])):
        lo=np.min([regions[i]['lo'] for i in roots],0);hi=np.max([regions[i]['hi'] for i in roots],0)
        qpos.append(limits_interval(a,b,lo,hi))
    budget=75000 if category=='signed_box' else 42000
    queue=[(k,0.,1.,i) for k in range(len(names)) for i in roots]
    leaves=[];unresolved=[];contact=[];queries=0;rounds=[];raw_min=np.full(6,np.inf);act={}
    def raw(q):
        return cache[q.tobytes()]
    for dep in range(38):
        if not queue:break
        keys={};work=[]
        for k,a,b,i in queue:
            v=(a+b)/2;q=points[k]+dq[k]*v+regions[i]['center']; key=q.tobytes()
            if key not in cache:keys[key]=q
            work.append((k,a,b,i,key))
        if queries+len(keys)>budget:
            unresolved.extend(queue);queue=[];break
        if keys:
            keylist=list(keys); probes=np.array([keys[key] for key in keylist])
            ds,bs,ps,cs=scene_query(probes,3)
            for j,key in enumerate(keylist):cache[key]=(ds[j],bool(bs[j]),ps[j].tolist(),cs[j])
            queries+=len(keys)
        nxt=[]
        for k,a,b,i,key in work:
            d,ok,pairs,cs=cache[key];r=regions[i];tm=travel[k]*(b-a)/2;er=r['rad']
            low=lower(d,tm+er+half[k]);allow=GOAL if min(d[:2])>GOAL else 0.
            if not ok or cs:
                contact.append(dict(leg=k,begin=a,end=b,fraction=(a+b)/2,region=i,physical_error_or_set_id=r['label'],delta_rad=r['center'].tolist(),q8=np.r_[np.frombuffer(key,dtype=np.float64),-.025,.025].tolist(),fields_m=d.tolist(),pair=pairs,contacts=cs,inside_joint_limits=ok))
            if min(d[:2])<min(raw_min[:2]):
                act=dict(leg=k,progress=(a+b)/2,reference_q6=(points[k]+dq[k]*(a+b)/2).tolist(),offset=r['center'].tolist(),physical_source_or_set_id=r['label'],global_m=float(d[0]),actual_pair=pairs)
            raw_min=np.minimum(raw_min,d)
            if min(low[:2])>allow and qpos[k]>=0 and ok and not cs:
                leaves.append([k,a,b,i,r['mass'],tm,er,half[k],*low.tolist(),*d.tolist(),*pairs])
            elif cs or not ok:
                unresolved.append((k,a,b,i))
            elif dep>=36:
                unresolved.append((k,a,b,i))
            elif er>tm and er>0:
                u,w=split(i);nxt.extend([(k,a,b,u),(k,a,b,w)])
            else:
                v=(a+b)/2;nxt.extend([(k,a,v,i),(k,v,b,i)])
        rounds.append(dict(level=dep,region_queries=len(work),new_native=len(keys),leaves=len(leaves),next=len(nxt)))
        if contact:
            unresolved.extend(nxt);queue=[];break
        queue=nxt
    unresolved+=queue
    coverage=[sum((row[2]-row[1])*row[4] for row in leaves if row[0]==k) for k in range(len(names))]
    # Every rectangle or finite-state partition conserves full mass, including a counterexample if any.
    accounting=[coverage[k]+sum((b-a)*regions[i]['mass'] for j,a,b,i in unresolved if j==k) for k in range(len(names))]
    assert np.allclose(accounting,1.,rtol=0,atol=1e-9),(category,accounting)
    positive=not unresolved and not contact and all(x>=0 for x in qpos)
    values=np.array([l[8:14] for l in leaves])
    summary=dict(method=name,category=category,pass_positive=positive,all_closed_progress_and_full_error_domain_covered=positive,
       error_count={'empirical':22835,'single':12,'corners':64,'registered25':25,'known_interior':1,'nominal':1,'signed_box':'continuum'}[category],
       audit_mass_certified_by_leg=coverage,accounting_including_rejections=accounting,numerical_reserve_m=NUM,target_floor_m=GOAL,
       method_new_native=queries,adaptive_levels=len(rounds),sampling_plus_time_half_allowance_m=half.tolist(),limit_headroom_rad=qpos,
       certified_leaves=len(leaves),unresolved_leaves=len(unresolved),actual_collision_witnesses=contact[:5],total_direct_collisions=len(contact),
       minimum_complete_by_field_m=values.min(0).tolist() if positive else None,
       minimum_observed_center_m=raw_min.tolist(),lowest_observed_center=act,field_names=FIELDS,rounds=rounds)
    with gzip.open(out/'positive_leaves.csv.gz','wt') as f:
        wr=csv.writer(f);wr.writerow(['leg','v_lo','v_hi','error_cell','fraction_error_set','path_half_arc_m','error_radius_m','one_ms_extra_m']+['lower_'+x for x in FIELDS]+['observed_'+x for x in FIELDS]+['world_pair','self_pair']);wr.writerows(leaves)
    with gzip.open(out/'error_region_membership.jsonl.gz','wt') as f:
        for i,r in enumerate(regions):
            f.write(json.dumps(dict(id=i,lo=r['lo'].tolist(),hi=r['hi'].tolist(),center=r['center'].tolist(),rad=r['rad'],label=r['label'],mass=r['mass'],error_set_indices=None if r['idx'] is None else r['idx'].tolist(),children=children.get(i,[])))+'\n')
    with gzip.open(out/'unresolved.csv.gz','wt') as f:wr=csv.writer(f);wr.writerow(['leg','v_lo','v_hi','error_cell']);wr.writerows(unresolved)
    save(out/'result.json',summary);return summary
def run(name,out):
    source=D/'candidate_paths/spatial_legs.json';design=read(source)['candidates'][name]
    q=np.array(design['waypoints_q8']);assert np.all(q[:,6:]==[-.025,.025]);legs=design['leg_names'];T=design['durations_s']
    cache={};ans={}
    for category in ('signed_box','single','nominal','empirical','corners','registered25','known_interior'):
        ans[category]=verify_category(out,name,category,q[:,:6],legs,T,cache)
    save(out/'continuous_result.json',dict(method=name,source=ref(source),categories=ans,unique_native_queries=len(cache),signed_box_interior_covered=ans['signed_box']['pass_positive'],new_integrations=0,controller_writes=0))
if __name__=='__main__':
    mode,name=sys.argv[1:3];spec=D/'candidate_paths/spatial_legs.json'
    if mode=='launch':launch('continuous_'+name,Path(__file__).resolve(),[name],deps()+[HERE/'cert_stations.py',spec])
    else:
        assert os.environ.get('INTEGRATED_SANDBOX')=='1';run(name,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

