"""Select A without evaluating B and issue the conditional upper bound before any B search."""
from near_geometry import *
from scipy.optimize import brentq
from projection_bound import projected_bound
from check_proposal_bound import test
import math
rows=[];geos={};candidates=[]
for i,d1 in enumerate([0,.025,-.025,.05,-.05,.075,-.075]):
    for k,d3 in enumerate([0,.025,-.025,.05,-.05,.075,-.075]):
        for axis in [4,5]:
            ident=f"A-J1{i}-J3{k}-ROOT{axis+1}"
            q=g.qlate.copy();q[[0,2]]+=[d1,d3]
            def val(delta):
                qq=q.copy();qq[axis]+=delta;return eval_q(qq)
            bounds=np.array([-.12,-.06,-.025,-.010,0,.010,.025,.06,.12]);obs=[val(v) for v in bounds];brackets=[]
            for n in range(len(bounds)-1):
                if obs[n] and obs[n+1] and (obs[n]['fov_ratio']-.22)*(obs[n+1]['fov_ratio']-.22)<=0:brackets.append((bounds[n],bounds[n+1]))
            row=dict(candidate_id=ident,near_limit=False,static_clear=False,stable_A=False,nomination=False,stable_min=None,stable_max=None,fov=None,distance_mm=None,joint_delta_norm_rad=None,reason='no sign-crossing toward interior target')
            rows.append(row)
            if not brackets:continue
            lo,hi=min(brackets,key=lambda b:abs(sum(b)))
            delta=brentq(lambda v:val(v)['fov_ratio']-.22,lo,hi,xtol=1e-11)
            q[axis]+=delta; o=physical(q); delta=float(np.linalg.norm(q-g.qlate));geos[ident]=keys(o)
            row.update(near_limit=near(o),static_clear=contactclear(o),fov=o["fov_ratio"],distance_mm=o["range_m"]*1000,joint_delta_norm_rad=delta)
            if not (bottomonly(o) and near(o) and contactclear(o) and delta>1e-8):
                row["reason"]="static contact, non-near, non-bottom-only, or identical source pose";continue
            ws=stable_stats(q); row.update(stable_min=ws["min_fov"],stable_max=ws["max_fov"],stable_A=ws["all_20_24"],reason="A_intermediate_valid")
            if ws["all_20_24"]:candidates.append((delta,ident,o,ws))
delta,ident,a,ws=min(candidates,key=lambda c:(c[0],c[1]))
next(row for row in rows if row["candidate_id"]==ident)["nomination"]=True
af=ROOT/"geometry/new_A_frozen.json"
save(af,dict(candidate_id=ident,role="frozen new near-contact A",A=a,stable=ws,delta_qnorm_from_reference_rad=delta,eligible_count=len(candidates),tested_A_seeds=len(rows),
    settled_state_sha256=sha(ROOT/'audit/init/independent_camera_settled/observed_start.json'),previous_comparison_state_sha256=sha(Path(CFG['settled_source'])),protocol_sha256=sha(ROOT/'configs/design_search.json'),model_sha256=g.VISION['model_sha256']))
write_csv(ROOT/"geometry/A_search.csv",rows);save(ROOT/"geometry/A_exploration_poses.json",geos)
# Compute the upper bound at the actual new A, never reusing a previous A upper bound.
p,r=g.pose(np.array(a["q_rad"]),True);xyz=(g.vertices-p)@r;c=(g.tar-p)@r
K=dict(zip(('fx','fy','cx','cy','width','height'),g.pr.k));K.update(near_m=g.pr.depth_range[0],far_m=g.pr.depth_range[1])
lim=[.003,math.radians(1),math.radians(1)]
b=projected_bound(xyz,c,K,lim)
assert abs(b["reference_fraction"]-a["fov_ratio"])<1e-9
bi=b['max_area_inside_px2']+.01;bo=max(0,b['min_area_outside_px2']-.01)
b.update(conservative_upper_with_roundoff=bi/(bi+bo),roundoff_guard_px2=.01,conditional_only_on_A_sha256=sha(af),selected_A_id=ident,
         vertices_A_optical_m=xyz.tolist(),center_A_optical_m=c.tolist(),K=K,scope="all B for this fixed new A and rigid carton if range/target view/camera SO3 bounds hold; no sufficiency and no workspace-wide claim")
# scipy's numpy binding provides RandomState, older numpy lacks default_rng; verify using equivalent seeded Gaussian directions explicitly.
from projection_bound import polygon,intersect,area
from check_proposal_bound import rotate
rng=np.random.RandomState(481);screen=np.asarray([[-.5,-.5],[g.w-.5,-.5],[g.w-.5,g.h-.5],[-.5,g.h-.5]]);peak=0.
for i in range(512):
    axis=g.unit(rng.normal(size=3));rayaxis=g.unit(np.cross(c,axis));cv=rotate(rayaxis,rng.uniform(-lim[1],lim[1]))@c*(1+rng.uniform(-lim[0],lim[0])/np.linalg.norm(c));v=(xyz+cv-c)@rotate(axis,rng.uniform(-lim[2],lim[2]))
    uv=v[:,:2]/v[:,2:]*[g.fx,g.fy]+[g.cx,g.cy];bb=np.asarray(b['intervals_uv']);assert np.all((uv>=bb[:,:,0])&(uv<=bb[:,:,1]))
    poly=polygon(uv);f=area(intersect(poly,screen))/area(poly);peak=max(f,peak);assert f<=b["conservative_upper_with_roundoff"]
b["random_consistency"]={"n":512,"seed":481,"max_fraction":peak}
save(ROOT/"geometry/new_A_upper_bound.json",b)
print(ident,ws,b["conservative_upper_with_roundoff"],len(candidates),flush=True)
