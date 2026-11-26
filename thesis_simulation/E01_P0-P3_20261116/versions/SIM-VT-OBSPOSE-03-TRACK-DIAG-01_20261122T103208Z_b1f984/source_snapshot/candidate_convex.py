"""Offline Link8 collision hull vs. carton OBB. All errors are from one physical source."""
import csv,itertools,json,sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parent))
from candidate_planning import OUT,OLD,ROOT,read,ref,save,SOURCE
from convex_pair import PairGeometry

def evaluate(key,geom,states,target):
    return np.array([geom.query(np.r_[x,target])['distance'] for x in states])
def endpoint(key):
    geom=PairGeometry();d=read(OUT/'design.json');s=read(SOURCE);eb=read(OUT/'error_bounds.json')
    q=np.array(d['original_'+key]+s['ctrl'][6:8]);target=s['carton_free_qpos']
    with np.load(ROOT/'tracking/joint_feedback.npz',allow_pickle=False) as tr:
        steps=tr['local_step']; error=tr['error'][steps>0];steps=steps[steps>0]
    assert len(error)==eb['formal_rows'] and np.array_equal(error.min(axis=0),eb['signed_min']) and np.array_equal(error.max(axis=0),eb['signed_max'])
    dist=evaluate(key,geom,q+error,target);k=int(np.argmin(dist))
    mag=np.array(eb['abs_max']);corn=np.array(list(itertools.product([-1.,1.],repeat=8)))*mag
    box=evaluate(key,geom,q+corn,target);j=int(np.argmin(box))
    single=np.vstack((np.diag(mag),-np.diag(mag)))
    sv=evaluate(key,geom,q+single,target)
    np.savez_compressed(OUT/('fixed_endpoint_'+key+'.npz'),source_step=steps,empirical_signed_distance_m=dist,box_corner_perturbations=corn,box_corner_signed_distance_m=box,single_axis_perturbations=single,single_axis_signed_distance_m=sv)
    result=dict(endpoint=key,nominal_m=float(evaluate(key,geom,[q],target)[0]),history_vectors=len(dist),historical_mixture_min_m=float(dist.min()),historical_mixture_penetration_cases=int((dist<0).sum()),lowest_history_step=int(steps[k]),lowest_error=error[k].tolist(),lowest_joint_q=(q+error[k]).tolist(),
        box_corner_count=len(corn),box_corner_min_m=float(box.min()),box_corner_counterexamples=int((box<0).sum()),lowest_corner_q=(q+corn[j]).tolist(),single_axis_min_m=float(sv.min()),single_axis_counterexamples=int((sv<0).sum()),q=q.tolist(),scope='archived carton settled pose, frozen observation endpoint, applied archived joint error is a constructed geometry counterfactual, never a new actual motion')
    save(OUT/('fixed_endpoint_'+key+'.json'),result)
    return result
def route(label):
    geom=PairGeometry();s=read(SOURCE);target=s['carton_free_qpos']
    p=OUT/'nominal'/label/'candidate.npz'
    with np.load(p,allow_pickle=False) as d:q=d['ref']
    ev=read(OUT/'error_bounds.json');errors=np.array([x['delta'] for x in ev['representative_source_rows']]);ids=np.array([x['step'] for x in ev['representative_source_rows']])
    chosen=np.unique(np.r_[np.arange(0,len(q),8),len(q)-1]);base=evaluate(label,geom,q[chosen],target)
    # Sparse empirical probes complement the distribution-free whole-path conservative bound.
    testidx=np.unique(np.r_[np.arange(0,len(q),120),chosen[int(np.argmin(base))],len(q)-1])
    minimum=np.inf; pair=None; hits=0
    grid=[]
    for k in testidx:
        ds=evaluate(label,geom,q[k]+errors,target);idx=int(np.argmin(ds))
        grid.append([int(k),float(ds.min()),int(ids[idx]),int((ds<0).sum())])
        hits+=int((ds<0).sum())
        if ds[idx]<minimum:minimum=float(ds[idx]);pair=dict(reference_index=int(k),history_source_step=int(ids[idx]),q=(q[k]+errors[idx]).tolist(),nominal_q=q[k].tolist(),q_error=errors[idx].tolist())
    with (OUT/(label+'_convex_sparse.csv')).open('x') as f:
        w=csv.writer(f);w.writerow(['reference_index','minimum_signed_distance_m','history_error_step','penetrating_probe_count']);w.writerows(grid)
    np.savez_compressed(OUT/(label+'_convex_nominal.npz'),sample_index=chosen,link8_carton_distance_m=base)
    result=dict(candidate=label,nominal_sample_min_m=float(min(base)),nominal_weakest_ref_index=int(chosen[np.argmin(base)]),empirical_probes=len(testidx)*len(errors),empirical_perturbed_min_m=minimum,sampled_counterexamples=hits,lowest_perturbation=pair,method='MuJoCo hull reference FK at each 8th row; finite observed-error probes on every 120th row + bottleneck; full-path conservative guarantee is evaluated separately through original FCL.')
    save(OUT/(label+'_convex_route.json'),result);return result
if __name__=='__main__':
    arg=sys.argv[1];jobs=['A','B'] if arg=='endpoint' else list(read(OUT/'nominal/all_nominal.json'))
    if arg=='route': jobs=[k for k in jobs if (OUT/'nominal'/k/'candidate.npz').exists()]
    with ProcessPoolExecutor(min(len(jobs),4)) as pool: result=list(pool.map(endpoint if arg=='endpoint' else route,jobs))
    save(OUT/('convex_all_'+arg+'.json'),result)

