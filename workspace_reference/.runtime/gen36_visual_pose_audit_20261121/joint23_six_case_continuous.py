"""Bound the frozen six-case maximum plane disagreement. Offline diagnosis only."""
import json,os,sys,tarfile,time
from pathlib import Path
import numpy as np

BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PRE=BASE/'gen36_offline_resume_20261121_a02'
sys.path.insert(0,str(BASE/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'))
from compare_frozen_pairs import MODELS,EVID,metric,sha,scale_plane
urdf,uh,eye,eh=MODELS['deployed']
assert sha(urdf)==uh and sha(eye)==eh
fk=metric.MetricFk(urdf.read_text());X0=metric.handeye(eye)[0]
raw=PRE/'refit_canonical_board.py'
assert sha(raw)=='207d665f641af73dd4844552ffae1fb9fbc0e74613ec9d83a0d7a4bccd75b8b3'
sources={str(urdf):uh,str(eye):eh,str(raw):sha(raw)}
def read(p):
    sources[str(p)]=sha(p);return json.loads(p.read_bytes())
plan=read(PRE/'canonical_refit_plan.json');assert plan['bounds_abs'][6:8]==[10,10]
src=raw.read_text();exec(compile(src[src.index('audit=BASE/'):src.index('\nresults={}')],str(raw),'exec'))
reg=read(PRE/'canonical_refit_results.json')['results']['unchanged']['regression']
binding=read(BASE/'gen36_board_resume_real_a03/rotation_model/six_case_origin_groups.json')['sources']
for p,h in sources.items():
    if p in binding:assert binding[p]==h
unique=sorted(set(tuple(q) for rs in cases.values() for r in rs for q in r[:2]));poses={}
def compose(q):
    chunks=[];T=np.eye(4)
    for org,i,a in fk.chain:
        T=T@org
        if i is None:continue
        assert np.isclose(np.linalg.norm(a),1.)
        rot=np.eye(4);rot[:3,:3]=metric.rotation(a,q[i]);T=T@rot
        if i in (1,2):
            skew=np.zeros((4,4));x,y,z=a;skew[:3,:3]=[[0,-z,y],[z,0,-x],[-y,x,0]]
            chunks.extend([T.copy(),skew]);T=np.eye(4)
    chunks.append(T@X0);assert len(chunks)==5
    return chunks
for q in unique:poses[q]=compose(q)
sets=[[(tuple(q0),tuple(q1),c0,c1,w) for q0,q1,c0,c1,w in rs] for rs in cases.values()]
D=sum(np.linalg.norm(t[:3,3]) for t,_,_ in fk.chain)+np.linalg.norm(X0[:3,3])
wmax=max(np.linalg.norm(w[:,:3],axis=1).max() for rs in sets for _,__,___,____,w in rs)
L_mm_rad=2000*(2*D+wmax)+1e-6
def measure(ab):
    tr={}
    angle=np.deg2rad(ab)
    for q,(a,k,b,l,c) in poses.items():
        e0,e1=angle.T
        m=np.eye(4)+np.sin(e0)[:,None,None]*k+(1-np.cos(e0))[:,None,None]*(k@k)
        n=np.eye(4)+np.sin(e1)[:,None,None]*l+(1-np.cos(e1))[:,None,None]*(l@l)
        tr[q]=(a@m@b)@n@c
    result=[];mindot=np.ones(len(ab))
    for rs in sets:
        max_error=np.zeros(len(ab))
        for q0,q1,n0,n1,w in rs:
            a,b=tr[q0],tr[q1]
            observed_normal=b[:,:3,:3]@n1[:3]
            reference_normal=a[:,:3,:3]@n0[:3]
            dot=np.sum(observed_normal*reference_normal,axis=1);mindot=np.minimum(mindot,np.abs(dot))
            world=w[:,:3]@a[:,:3,:3].transpose(0,2,1)+a[:,None,:3,3]
            in_arrival=np.sum((world-b[:,None,:3,3])*observed_normal[:,None,:],axis=2)+n1[3]
            error=1000*(np.where(dot>=0,1.,-1.)[:,None]*in_arrival-w@n0)
            max_error=np.maximum(max_error,np.max(abs(error),axis=1))
        result.append(max_error)
    return np.array(result).T,mindot
def batched(ab):
    chunks=[measure(ab[i:i+1024]) for i in range(0,len(ab),1024)]
    return np.vstack([s for s,_ in chunks]),np.concatenate([d for _,d in chunks])
def independent(ab):
    z=np.zeros(10);z[6:8]=ab;return [score(z)[n]['max_mm'] for n in cases]
checks=[]
for point in [[0,0],[-10,10],[8.25,-3.125],[-5.5,.33],[10,-10]]:
    vals,_=measure(np.array([point]));direct=independent(point);np.testing.assert_allclose(vals[0],direct,rtol=0,atol=1e-8)
    if point==[0,0]:np.testing.assert_allclose(vals[0],[reg[n]['max_mm'] for n in cases],rtol=0,atol=1e-8)
    checks.append(dict(offset_deg=point,six_original_mm=direct,largest_abs_delta_mm=float(np.max(abs(vals[0]-direct)))))
# Report a uniform inclusive 0.1-degree scan, distinct from any later covering proof.
axis=np.linspace(-10,10,201); mesh=np.stack(np.meshgrid(axis,axis,indexing='ij'),axis=-1).reshape(-1,2)
values,dot=batched(mesh);peak=values.max(1);best=peak.argmin()
start=time.monotonic()
out=dict(case_order=list(cases),exposures=[len(r) for r in cases.values()],source_digest=sources,qualification='diagnostic only; historical cases already examined. No motion or deployable configuration.',
    parameter_box_deg=[[-10,10],[-10,10]],single_thread_env={k:os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')},niceness=os.nice(0),
    unique_joint_poses=len(poses),baseline_and_independent_checks=checks,grid=dict(count=len(mesh),step_deg=.1,all_six_pass=int(np.sum(peak<=7.)),best_max_mm=float(peak[best]),best_each_mm=values[best].tolist(),
    per_case_passing_gridpoints=(values<=7.).sum(0).tolist()),continuous=dict(method='Direct adaptive square subdivision. A rejecting center witness remains above threshold throughout the box if its excess exceeds a global analytic Lipschitz allowance. Relative orientation sign at all witnesses is guarded separately. No interpolation.',L_mm_per_rad=L_mm_rad,
    chain_plus_camera_m=D,maximum_footprint_norm_camera_m=wmax,rounding_allowance_mm=.00001,levels=[]))
if np.any(peak<=7.):
    match=independent(mesh[best]);assert max(match)<=7
    out['continuous'].update(outcome='FEASIBLE_RECORDED_POINT',match_mm=match)
else:
    centers=np.zeros((1,2));side_half=10.;area=0.;certified_minimum=float('inf')
    for level in range(23):
        mv,md=batched(centers);height=mv.max(1);radius=np.deg2rad(2*side_half)
        lower=height-radius*L_mm_rad-.00001
        bound_ok=(lower>7)&(md>2*radius+1e-10)
        if bound_ok.any():certified_minimum=min(certified_minimum,float(lower[bound_ok].min()))
        area+=bound_ok.sum()*(2*side_half)**2
        out['continuous']['levels'].append(dict(level=level,cells=len(centers),half_side_deg=side_half,certified=int(bound_ok.sum()),unresolved=int((~bound_ok).sum()),smallest_orientation_dot=float(md.min())))
        if bound_ok.all():
            np.testing.assert_allclose(area,400,rtol=0,atol=1e-8)
            out['continuous'].update(outcome='WHOLE_CLOSED_BOX_EXCLUDED',covered_area_square_deg=area,smallest_cell_lower_bound_mm=certified_minimum);break
        uncertain=centers[~bound_ok];side_half*=.5
        child=side_half*np.array([[-1.,-1.],[-1.,1.],[1.,-1.],[1.,1.]])
        if len(uncertain)*4>60000:
            out['continuous'].update(outcome='INCOMPLETE_BOUND',unresolved_area_square_deg=400-area);break
        centers=(uncertain[:,None,:]+child[None,:,:]).reshape(-1,2)
    else:out['continuous']['outcome']='INCOMPLETE_BOUND'
out['continuous']['proof_elapsed_s']=time.monotonic()-start
p=Path(sys.argv[1]);p.open('x').write(json.dumps(out,indent=2,allow_nan=False))
print(out['grid'],out['continuous'],flush=True)
