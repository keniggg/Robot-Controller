"""Finite joint-space optimization and per-boundary checks with the A identity sealed."""
from near_geometry import *
from scipy.optimize import minimize,brentq
from functools import lru_cache
import math

af=ROOT/"geometry/new_A_frozen.json";bf=ROOT/"geometry/new_A_upper_bound.json"
a_info=read(af);proof=read(bf)
assert sha(af)==proof["conditional_only_on_A_sha256"] and proof["conservative_upper_with_roundoff"]<.9
a=a_info["A"];qa=np.array(a["q_rad"])
protocol=read(ROOT/'configs/B_search_interior.json')
rng=np.random.RandomState(20261122)
class Objective:
    def __init__(self):self.n=0
    @lru_cache(maxsize=512)
    def read(self,qtuple):
        self.n+=1
        b=eval_q(np.asarray(qtuple));return b,g.match(a,b) if b else {}
    def metrics(self,q):
        return self.read(tuple(q))
    def strict(self,q,cap):
        b,c=self.metrics(q)
        if not c:return np.full(7,-1e4)
        return np.array([cap-c["range_delta_mm"]/3.,cap-c["axial_delta_mm"]/3.,
            cap-c["orientation_deg"],cap-c["target_view_deg"],
            cap-c["abs_log_scale"]/c["log_scale_limit"],cap-c["delta_center_u_px"]/c["horizontal_limit_px"],
            1.-abs(b["range_m"]-CFG["reference_distance_m"])/.003])
    def score(self,q):
        b,c=self.metrics(q)
        return 1e7 if not c else float(np.mean((1.-self.strict(q,1.)[:6])**2))
    def fov(self,q):
        b,c=self.metrics(q);return b["fov_ratio"] if c else -1.
objective=Objective()
def compare_over_stable(q):
    vals=[];flags=[]
    for x in stable:
        g.d.qpos[6:]=np.r_[x['robot_qpos'][6:8],x['target_pos_m'],x['target_quaternion_wxyz']]
        g.mj.mj_kinematics(g.m,g.d);g.mj.mj_camlight(g.m,g.d)
        g.tar=g.d.xpos[g.pr.body].copy()
        g.vertices=np.vstack((g.pr.box@g.d.geom_xmat[g.pr.geom].reshape(3,3).T+g.d.geom_xpos[g.pr.geom],
                  g.pr.skin@g.d.xmat[g.pr.body].reshape(3,3).T+g.tar))
        ax=eval_q(qa);bx=eval_q(q);cc=g.match(ax,bx)
        ck={k:v for k,v in cc["checks"].items() if k!="B"}
        ck["near"]=near(bx)
        flags.append(ck);vals.append((ax["fov_ratio"],bx["fov_ratio"]))
    settle()
    return dict(n=len(stable),first=s,last=e,B_min_fov=min(z[1] for z in vals),B_max_fov=max(z[1] for z in vals),
        A_min_fov=min(z[0] for z in vals),A_max_fov=max(z[0] for z in vals),
        strict_similarity_all=all(all(z.values()) for z in flags),all_per_gate={k:all(v[k] for v in flags) for k in flags[0]},
        strict_failed_frames=sum(not all(z.values()) for z in flags),all_B90=all(z[1]>=.9 for z in vals))
rows=[];candidates={};indexed={}
def add(q,ident,mode,seed,optimized,solver):
    q=np.asarray(q,float);b=physical(q)
    row=dict(id=ident,mode=mode,seed=seed,solver_status=solver,iterations=optimized,
        fov=None,range_mm=None,axial_mm=None,range_difference_mm=None,axial_difference_mm=None,
        target_view_deg=None,orientation_deg=None,scale_ratio=None,horizontal_delta_px=None,
        within_limits=False,contact_clear=False,strict_similarity=False,near=False,
        all101_strict=False,strict_failed_frames=None,min_B_fov=None,all101_B90=False,score=None,nomination="",reason="no positive-depth projection")
    rows.append(row)
    if b is None:return
    c=g.match(a,b);ck={k:v for k,v in c["checks"].items() if k!="B"}
    ws=compare_over_stable(q)
    strict=all(ck.values()) and near(b)
    row.update(fov=b["fov_ratio"],range_mm=1000*b["range_m"],axial_mm=1000*b["axial_m"],
        range_difference_mm=c["range_delta_mm"],axial_difference_mm=c["axial_delta_mm"],target_view_deg=c["target_view_deg"],
        orientation_deg=c["orientation_deg"],scale_ratio=c["equivalent_linear_scale_ratio"],horizontal_delta_px=c["delta_center_u_px"],
        within_limits=b["joint_limits_ok"],contact_clear=contactclear(b),strict_similarity=strict,near=near(b),
        all101_strict=ws["strict_similarity_all"],strict_failed_frames=ws["strict_failed_frames"],min_B_fov=ws["B_min_fov"],
        all101_B90=ws["all_B90"],score=objective.score(q),reason="evaluated candidate")
    candidates[ident]=dict(candidate_id=ident,q_rad=q.tolist(),B=b,match=c,stable=ws)
    indexed[ident]=row
def sortstrict(available,alls):
    ids=[row["id"] for row in available if row["strict_similarity"] and row["contact_clear"] and (row["all101_strict"] or not alls)]
    return max(ids,key=lambda id:(indexed[id]["min_B_fov"] if alls else indexed[id]["fov"],indexed[id]["fov"]))
def nominate(ident,label):
    row=indexed[ident];row['nomination']=(row['nomination']+' '+label).strip()
    b=candidates[ident];return dict(candidate_id=ident,role=label,q_rad=b['q_rad'],A_q_rad=a['q_rad'],B_q_rad=b['q_rad'],source_id=a_info['candidate_id'],
                                   candidate_geometry="geometry/B_candidate_details.json",source_window=ws_source())
def ws_source():return {"scope":"design at current qualified step 128, with target/window 28..128 checked", "settled_source_sha256":a_info["settled_state_sha256"],"A_reference_sha256":sha(af)}
def main():
    p=np.array(a["camera_world_m"]);r=np.array(a["rotation_world_from_optical_cv"])
    seeds=[qa]
    for vrot,vview,dr in [(i,j,k) for i,j in [(0,.9),(.9,0),(.9,.9),(.9,-.45)] for k in [-.0025,0.,.0025]]:
        pp,rr=g.adjustable(a,vview,vrot,dr);q,*_=g.run_ik(pp,rr,qa);seeds.append(q)
    for name,cap in [(x["id"],x["cap_factor"]) for x in protocol['strict_modes']]:
        for i,seed in enumerate(seeds):
            scope=.26
            bounds=list(zip(np.maximum(g.qlo,qa-scope),np.minimum(g.qhi,qa+scope)))
            fun=lambda q:-objective.fov(q)
            out=minimize(fun,seed,method="SLSQP",bounds=bounds,
                constraints=[dict(type="ineq",fun=lambda q:objective.strict(q,cap))],options=dict(maxiter=120,ftol=1e-11))
            add(out.x,f"B-{name}-{i:02}",name,i,out.nit,str(out.message))
    max_id=sortstrict([x for x in rows if x['mode']=='strict_max'],False)
    legal=sortstrict([x for x in rows if x['mode'].startswith('strict')],True)
    robust=sortstrict([x for x in rows if x['mode']=='strict_margin'],True)
    nom=[nominate(max_id,"strict_final_step_best"),nominate(legal,"strict_full_window_best"),nominate(robust,"strict_margin_full_window")]
    save(ROOT/"geometry/strict_finalists.json",dict(A_id=a_info["candidate_id"],A_q_rad=qa.tolist(),candidates=nom))
    print("STRICT",[(v['candidate_id'],indexed[v['candidate_id']]['fov'],indexed[v['candidate_id']]['min_B_fov']) for v in nom],flush=True)
    ops=[]
    for goal in protocol["operational_B_design_fov"]:
        for case in ["sensor_plane","constant_range","camera_pitch"]:
            def geom(x):
                if case=="sensor_plane":return p+x*r[:,1],r
                if case=="constant_range":return g.adjustable(a,math.degrees(x),0.,0.)
                return p,r@g.turn(-x)
            top=.09 if case=="sensor_plane" else .55
            dist=brentq(lambda x:g.observation(*geom(x))["fov_ratio"]-goal,0,top)
            q,e,t=g.run_ik(*geom(dist),qa)
            key=f"B-OP-{case}-{int(round(goal*1000))}"
            add(q,key,"operational_"+case,0,1,f"IK endpoint residual {e:.3e}m/{t:.3e}deg");ops.append((goal,q,key))
    for goal in protocol["operational_B_design_fov"]:
        for i,(gg,q,key) in enumerate([z for z in ops if z[0]==goal]):
            bounds=list(zip(np.maximum(g.qlo,qa-.6),np.minimum(g.qhi,qa+.6)))
            out=minimize(objective.score,q,method="SLSQP",bounds=bounds,
                        constraints=[dict(type="ineq",fun=lambda q:objective.fov(q)-goal-.0000001)],
                        options=dict(maxiter=160,ftol=1e-10))
            add(out.x,f"B-OP-compromise-{int(round(goal*1000))}-{i}","operational_compromise",key,out.nit,str(out.message))
    available=[row for row in rows if '925' in row['id'] and row['mode'].startswith('operational') and row['contact_clear'] and row['all101_B90']]
    available.sort(key=lambda row:(row['score'],row['id']))
    if available:nom.append(nominate(available[0]['id'],"operational_B90_margin"))
    # Register an operational structural alternative in case the compromise has insufficient true clearance.
    structural=[row for row in available if row['mode']!='operational_compromise']
    if structural and structural[0]['id']!=available[0]['id']:nom.append(nominate(structural[0]['id'],"operational_B90_structural_alternative"))
    aggregate=dict(A_id=a_info["candidate_id"],A_q_rad=qa.tolist(),A=a,upper_conditional_on_A=proof["conservative_upper_with_roundoff"],
        candidates=nom,exploration_count=len(rows),objective_kinematic_evaluations=objective.n,revision="frozen geometric nominations, independent native receipts pending",**ws_source())
    write_csv(ROOT/"geometry/B_search.csv",rows);save(ROOT/"geometry/B_candidate_details.json",candidates)
    save(ROOT/"geometry/finalists.json",aggregate)
    print("FINAL",[(c['role'],c['candidate_id'],indexed[c['candidate_id']]['fov']) for c in nom],flush=True)
if __name__=='__main__':main()
