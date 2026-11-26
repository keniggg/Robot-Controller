"""Forward kinematic contact check of the preregistered configurations on fresh MjData."""
import argparse
import sys
from pathlib import Path
from native_prepare import BASE, ROOT, MODEL, read, ref, save, model_and_nominal


def probe(filename):
    qlist=read(filename)
    assert not any(len(p['q'])!=6 for p in qlist['ordered_pose_vectors'])
    sys.path.insert(0,str(BASE/'source/worktree'))
    from simulation_validation.trajectory_component import motion_contact_failure
    results=[]
    for item in [dict(id='nominal',q=qlist['start_q'])]+qlist['ordered_pose_vectors']:
        mj, np, m, d, names=model_and_nominal()
        d.qpos[:6]=item['q']
        d.ctrl[:6]=item['q']
        mj.mj_forward(m,d)
        contacts=[]
        gi=m.geom('target_obb').id
        si=m.geom('carton_work_support_geom').id
        for c in d.contact:
            i,j=int(c.geom1),int(c.geom2)
            contacts.append(dict(geom1=i,geom2=j,body1=m.body(m.geom_bodyid[i]).name,body2=m.body(m.geom_bodyid[j]).name,
                distance_m=float(c.dist),efc_address=int(c.efc_address),target_support=set([i,j])=={gi,si}))
        table=m.geom('carton_work_support_geom').id
        base_mount=m.geom('fixed_base_mount_geom').id
        pairs={}
        for name,k in [('target',gi),('worktop',table),('fixed_mount',base_mount)]:
            rows=[]
            for g in range(m.ngeom):
                body=int(m.geom_bodyid[g])
                if m.body(body).name not in {'Link'+str(i) for i in range(1,9)}|{'Grasp_base'} or (int(m.geom_contype[g])|int(m.geom_conaffinity[g]))==0:
                    continue
                gap=float(mj.mj_geomDistance(m,d,k,g,1.0,None))
                rows.append(dict(geom_id=g,body=m.body(body).name,gap_m=gap))
            pairs[name]=sorted(rows,key=lambda row:row['gap_m'])[:2]
        cid=m.camera('unknown_rgbd').id
        results.append(dict(candidate=item['id'],geom_contacts=contacts,original_motion_contact_failure=motion_contact_failure(contacts),
            robot_geometric_pair_nearest=pairs,arm_joints_rad=d.qpos[:6].tolist(),finger_slides_m=d.qpos[6:8].tolist(),
            nominal_aperture_m=float(d.qpos[7]-d.qpos[6]),ctrl_limits_ok=bool(np.all(d.ctrl>=m.actuator_ctrlrange[:,0]) and np.all(d.ctrl<=m.actuator_ctrlrange[:,1])),
            mechanical_limits_ok=bool(np.all(d.qpos[:8]>=m.jnt_range[:8,0]) and np.all(d.qpos[:8]<=m.jnt_range[:8,1])),
            wrist_camera_position_m=d.cam_xpos[cid].tolist(),wrist_camera_rotation_mj=d.cam_xmat[cid].reshape(3,3).tolist(),
            target_pose_world=d.qpos[8:].tolist(),support_contact_count=sum(c['target_support'] for c in contacts),time_s=d.time))
    save(ROOT/'results'/('native_static_'+qlist['id']+'.json'),dict(candidates=results,source=ref(filename),model=ref(MODEL),
        guard_source=ref(BASE/'source/worktree/simulation_validation/trajectory_component.py'),mj_step_count=0,stable_support_qualified=False))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('config',type=Path)
    probe(ap.parse_args().config)

