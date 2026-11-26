"""Per-candidate empirical and conservative joint-error margin checks in original collision scene."""
import itertools,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from candidate_planning import *


def perturbations():
    e=read(OUT/'error_bounds.json');m=np.array(e['abs_max'])
    return ([('nominal',0,np.zeros(8))]+[('empirical',r['step'],np.array(r['delta'])) for r in e['representative_source_rows']]
        +[('single_axis',i,v) for i,v in enumerate(np.vstack([np.diag(m),-np.diag(m)]))]
        +[('joint_box_corner',i,np.array(v)*m) for i,v in enumerate(itertools.product([-1.,1.],repeat=8))])


def sample_probe(out,case):
    label,q=case;spec=perturbations();qs=[list(q+d) for _,_,d in spec]
    n=native_obj(out/label,True)
    r=n.request('probe','inspect_archived_or_counterfactual_states',states=qs,detailed=False)
    data=[]
    for s,got,wanted in zip(spec,r['rows'],qs):
        assert np.array_equal(np.array(got['q8_readback'],float),wanted)
        col=got['collision']=='true';contacts=got['contacts'] or []
        data.append(dict(test=s[0],original_step_or_index=s[1],q8=wanted,mechanical_bounds_pass=got['bounds']=='true',collision=col,
           contacts=[dict(a=x['a'],b=x['b'],depth_m=float(x['depth'])) for x in contacts],
           world_m=None if col else float(got['world']),self_m=None if col else float(got['self'])))
    save(out/(label+'_summary.json'),data); return label,data


def refine(out,label):
    status=read(OUT/'nominal/all_nominal.json')[label]
    pp=OUT/'nominal'/label
    with (pp/'geometric_fcl/distances.csv').open() as f:rows=list(csv.DictReader(f))
    ar=np.array([[int(x['ref_index']),float(x['world_m']),float(x['self_m'])] for x in rows])
    with np.load(pp/'candidate.npz',allow_pickle=False) as f:q=f['ref']
    r=fresh_inputs()[1][:6];segs=read(pp/'segments.json');speed=max(float(np.dot(i['vmax'],r)) for i in segs)
    stable_world=float('inf');stable_self=float('inf');bad_intervals=[];refined=[]
    for a,b in zip(ar,ar[1:]):
        h=(b[0]-a[0])*DT/2*speed
        w=min(a[1],b[1])-h-1e-8; s=min(a[2],b[2])-2*h-1e-8
        if w>0 and s>0:stable_world=min(stable_world,w);stable_self=min(stable_self,s)
        else:bad_intervals.append((int(a[0]),int(b[0])))
    ids=sorted({j for a,b in bad_intervals for j in range(a,b+1)})
    checked={};chunks=list(range(0,len(ids),800))
    def go(first):
        ii=ids[first:first+800];qq=q[ii,:6].tolist()
        if len(qq)==1:qq=qq*2
        d=native_obj(out/'yaw_local_refinement'/('chunk_%04d'%first))
        rec=d.request('verify','verify_references',reference_positions=qq); rr=rec['reference_checks']
        assert rec['verified']=='true' and all(x['valid']=='true' for x in rr) and np.array_equal(np.array([x['positions'] for x in rr],float),qq)
        return {k:(float(x['world_distance_m']),float(x['self_distance_m'])) for k,x in zip(ii,rr)}
    with ThreadPoolExecutor(max_workers=4) as ex:
        for group in ex.map(go,chunks):checked.update(group)
    for a,b in bad_intervals:
        ww=min(checked[i][0] for i in range(a,b+1));ss=min(checked[i][1] for i in range(a,b+1))
        w=ww-speed*DT/2-1e-8;s=ss-speed*DT-1e-8
        stable_world=min(stable_world,w);stable_self=min(stable_self,s)
        refined.append((a,b,ww,ss,w,s))
    with (out/'yaw_subinterval_refinement.csv').open('x') as f:
        wr=csv.writer(f);wr.writerow(['begin','end','min_world_m','min_self_m','world_continuous_lower_m','self_continuous_lower_m']);wr.writerows(refined)
    result=dict(label=label,first_grid_status=ref(pp/'nominal_status.json'),qualified=bool(min(stable_world,stable_self)>0),coarse_grid_positive_intervals=len(ar)-1-len(bad_intervals),critical_intervals=len(bad_intervals),exact_2ms_points_checked=len(ids),nominal_global_world_lower=float(stable_world),nominal_global_self_lower=float(stable_self),halfstep_refined_seconds=DT/2,sampled_world_min=float(min(status['nominal'],min(v[0] for v in checked.values()) if checked else float('inf'))))
    save(out/'yaw_refinement.json',result);return result


def run_envelope(out):
    src=read(SOURCE); design=read(OUT/'design.json'); nominal=read(OUT/'nominal/all_nominal.json')
    cases=[(goal,np.array(design['original_'+goal]+src['ctrl'][6:8])) for goal in ('A','B')]
    for label,x in nominal.items():
        with np.load(OUT/'nominal'/label/'candidate.npz',allow_pickle=False) as f:q=f['ref']
        cases.append((label,q[x['fcl_world_min_reference_index']]))
    with ThreadPoolExecutor(max_workers=4) as ex:probes=dict(ex.map(lambda c:sample_probe(out,c),cases))
    summary={}
    for label,rs in probes.items():
        summary[label]={}
        for name in ('nominal','empirical','single_axis','joint_box_corner'):
            rows=[r for r in rs if r['test']==name]; bad=[r for r in rows if r['collision']]
            summary[label][name]=dict(count=len(rows),collision_counterexamples=len(bad),out_of_bounds=sum(not r['mechanical_bounds_pass'] for r in rows),
                  first_counterexample=bad[0] if bad else None,terminal_history_error_22835=next((r for r in rows if name=='empirical' and r['original_step_or_index']==22835),None))
    save(out/'empirical_and_independent_probes.json',summary)
    refine(out,'VIA_YAW')

