"""Independent zero-step MuJoCo construction at registered original FCL path witnesses."""
import json,sys
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];D=R.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
sys.path.insert(0,str(D/'source_snapshot'))
from convex_pair import PairGeometry,mj
from candidate_planning import SOURCE,ref,read,save
def main():
    data=PairGeometry();m,d=data.m,data.d;source=read(SOURCE)
    cid=int(m.geom('target_obb').id);sid=int(m.geom('carton_work_support_geom').id)
    rows=[]
    for label in ('original_r2','SMALL_CORRECTION'):
        base=R/'collision_analysis'/('path_robust_'+label)
        w=read(base/'summary.json');probes=[]
        for kind,v in w['results'].items():
            witness=v['fcl_collision_witness']
            if witness:
                probes.append((kind,witness['q8'],witness['reference_index'],witness['error_id'],witness['contacts']))
        if label=='SMALL_CORRECTION':
            sec=read(R/'collision_analysis'/('path_section_'+label)/'empirical_section.json')
            probes.append(('exact_empirical_weakest_at_section',sec['worst_q8'],sec['ref_index'],sec['argmin_recorded_local_step'],sec['worst_contacts']))
        for name,q,k,err,FCL in probes:
            mj.mj_setState(m,d,np.array(source['state']),mj.mjtState.mjSTATE_INTEGRATION)
            d.qpos[:8]=q;d.qvel[:]=0
            mj.mj_forward(m,d)
            pairs=[]
            for e in d.contact[:d.ncon]:
                a,b=int(e.geom1),int(e.geom2)
                if {a,b}=={cid,sid}:continue
                def identity(g):
                    name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,g)
                    return {'geom':g,'geom_name':name,'body':mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,int(m.geom_bodyid[g]))}
                pairs.append(dict(a=identity(a),b=identity(b),dist_m=float(e.dist),efc=int(e.efc_address)))
            exact=data.query(d.qpos.copy())['distance']
            rows.append(dict(path=label,group=name,ref_index=k,error_id=err,q8=q,fcl_contact=FCL,mujoco_non_support_contacts=pairs,mujoco_link8_carton_signed_hull_m=exact))
    save(R/'collision_analysis/path_mujoco_witnesses.json',dict(source=ref(SOURCE),cases=rows,steps=0,formal_trials=0,semantics='static constraint construction only; active indices do not establish a dynamic impact or force'))
if __name__=='__main__':main()

