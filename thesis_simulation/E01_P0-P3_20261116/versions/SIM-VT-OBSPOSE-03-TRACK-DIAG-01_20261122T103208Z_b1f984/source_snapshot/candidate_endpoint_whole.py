"""Frozen MuJoCo constraint construction at fixed A/B with measured joint errors. Zero mj_step."""
import itertools,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from candidate_planning import OUT,ROOT,SOURCE,read,save,ref
from convex_pair import PairGeometry,mj
def main():
    g=PairGeometry();m,d=g.m,g.d; src=read(SOURCE);design=read(OUT/'design.json')
    env=read(OUT/'error_bounds.json'); R=env['representative_source_rows'];qm=np.array(env['abs_max'])
    names={i:mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,i) for i in range(m.ngeom)}
    frozen=(m.geom('carton_work_support_geom').id,m.geom('target_obb').id)
    results=[]
    for goal in 'AB':
        nominal=np.array(design['original_'+goal]+src['ctrl'][6:8])
        tests=[('nominal',0,np.zeros(8))]+[('empirical',r['step'],np.array(r['delta'])) for r in R]
        tests += [('single_axis',k,v) for k,v in enumerate(np.vstack((np.diag(qm),-np.diag(qm))))]
        tests += [('box_corner',k,np.array(sign)*qm) for k,sign in enumerate(itertools.product([-1,1],repeat=8))]
        for label,k,err in tests:
            joint=nominal+err; d.qpos[:]=np.r_[joint,src['carton_free_qpos']]
            d.qvel[:]=0;d.ctrl[:]=nominal;mj.mj_forward(m,d)
            cs=[]
            for c in d.contact[:d.ncon]:
                ids=(c.geom1,c.geom2)
                if set(ids)==set(frozen):continue
                cs.append(dict(pair=[names[j] for j in ids],ids=list(map(int,ids)),contact_dist_m=float(c.dist),efc_address=int(c.efc_address),active=int(c.efc_address)>=0))
            results.append(dict(goal=goal,test=label,step_or_index=k,q8=joint.tolist(),dq8=err.tolist(),original_open_control=nominal[6:].tolist(),contacts=cs,flags={'any_active':any(x['active'] for x in cs)}))
    save(OUT/'fixed_endpoint_whole_mujoco.json',dict(cases=results,model_sha256=src['model_sha256'],class_name='counterfactual static geometry',rationale='Frozen settled carton pose, qvel=0, unchanged endpoint open ctrl, original mj_forward. efc>=0 identifies a constraint row, no subsequent time integration or force measurement.',steps=0))
if __name__=='__main__':main()

