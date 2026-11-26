"""Finite private world-initialization study, never a grasp/view planner.

Fit wrist camera positions to seven predeclared support-view geometries using
three frozen joint seeds each. These are initialization proposals only: every
subsequent image, collision, stability and original task check still applies.
No model values are changed and no physical step or execution is performed.
"""
import argparse
import json
import math
import os
from pathlib import Path
import uuid

from .a_dynamic_model import prepare
from .evidence import reference, write_new


def roll_policy(criteria):
    """An explicit world-initialization choice; no execution gate is changed."""
    policy=criteria.get('initialization_roll_policy','optical_direction_only')
    if policy not in ('optical_direction_only','horizontal_jaw_axis_v1'):
        raise ValueError('unknown initial roll policy')
    return policy


def gravity_alignment(np,axis,gravity):
    axis=np.asarray(axis,dtype=float);gravity=np.asarray(gravity,dtype=float)
    if (axis.shape!=(3,) or gravity.shape!=(3,) or not np.isfinite(axis).all()
            or not np.isfinite(gravity).all() or abs(float(np.linalg.norm(axis))-1.)>1e-5
            or float(np.linalg.norm(gravity))<=0.):
        raise ValueError('finite unit jaw axis and nonzero original gravity required')
    return float(axis@gravity/np.linalg.norm(gravity))


def robot_contacts(mj,model,data,placeholder_target):
    """Reject robot/support contacts; final scene separately checks its target."""
    rows=[]
    for ct in data.contact:
        ids=[int(model.geom_bodyid[g]) for g in (ct.geom1,ct.geom2)]
        if placeholder_target in ids or ids[0]==ids[1]:continue
        rows.append(dict(bodies=[mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,b) for b in ids],
                         distance_m=float(ct.dist)))
    return rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('static-scene','static-zip','nominal-camera-registration',
                'measured-camera-configuration','joint-seeds','criteria'):
        p.add_argument('--'+key,type=Path,required=True)
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel-isolated private initialization only')
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    criteria=json.loads(args.criteria.read_bytes())
    policy=roll_policy(criteria)
    targets=criteria['camera_targets']
    if len(targets)!=7 or criteria['maximum_solver_evaluations']!=150:
        raise ValueError('exact frozen seven-target budget required')
    c=prepare(root,args.static_scene,args.static_zip,'mujoco-'+uuid.uuid4().hex,
              'mimic_adjacent_implicit',.045)
    from .nominal_camera import install
    install(c,args.nominal_camera_registration)
    from .measured_camera import install
    install(c,args.measured_camera_configuration)
    mj,np,m=c['mj'],c['np'],c['model']
    from scipy.optimize import least_squares
    seeds=np.asarray(json.loads(args.joint_seeds.read_bytes()),float)
    if seeds.shape!=(3,6) or not np.isfinite(seeds).all():
        raise ValueError('exactly three finite frozen six-joint seeds required')
    d=mj.MjData(m)
    joint=np.asarray(c['joints'][:6]);adr=m.jnt_qposadr[joint]
    limits=m.jnt_range[joint];lo=limits[:,0]+.01;hi=limits[:,1]-.01
    camera=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
    finger=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,'right_finger')
    if finger<0:raise ValueError('original right-finger axis unavailable')
    rows=[];selected=[]
    for i,t in enumerate(targets):
        radius,azimuth,elevation,distance=(float(t[k]) for k in
            ('target_radius_m','azimuth_deg','camera_elevation_deg','camera_distance_m'))
        azimuth,elevation=map(math.radians,(azimuth,elevation))
        radial=np.asarray([math.cos(azimuth),math.sin(azimuth),0.])
        center=radius*radial+np.asarray([0.,0.,.005])
        desired=center-distance*math.cos(elevation)*radial+np.asarray([0.,0.,distance*math.sin(elevation)])
        direction=(center-desired)/distance
        alternatives=[]
        for j,seed in enumerate(seeds):
            initial=np.clip(seed,lo,hi)
            mj.mj_resetData(m,d)
            for finger,value in zip(c['joints'][6:],(-.0225,.0225)):
                d.qpos[m.jnt_qposadr[finger]]=value
            calls=[0]
            def residual(q):
                calls[0]+=1
                d.qpos[adr]=q
                mj.mj_forward(m,d)
                forward=-d.cam_xmat[camera].reshape(3,3)[:,2]
                if policy=='horizontal_jaw_axis_v1':
                    return np.r_[5.*(d.cam_xpos[camera]-desired),forward-direction,
                                 gravity_alignment(np,d.xaxis[finger],m.opt.gravity),
                                 .0001*(q-initial)]
                return np.r_[5.*(d.cam_xpos[camera]-desired),forward-direction,
                             .0001*(q-initial)]
            result=least_squares(residual,initial,bounds=(lo,hi),max_nfev=150,
                                 ftol=1e-10,xtol=1e-10,gtol=1e-10)
            residual(result.x)
            position_error=float(np.linalg.norm(d.cam_xpos[camera]-desired))
            forward=-d.cam_xmat[camera].reshape(3,3)[:,2]
            angular_error=math.acos(float(np.clip(forward@direction,-1.,1.)))
            alignment=gravity_alignment(np,d.xaxis[finger],m.opt.gravity)
            contacts=robot_contacts(mj,m,d,c['target_id'])
            roll_ok=(policy=='optical_direction_only' or (abs(alignment)<=.01 and not contacts))
            row=dict(target_index=i,seed_index=j,solver_success=bool(result.success),
                solver_status=int(result.status),solver_nfev=int(result.nfev),
                actual_residual_calls=calls[0],joint_positions_rad=result.x.tolist(),
                camera_position_base_m=d.cam_xpos[camera].tolist(),
                desired_camera_position_base_m=desired.tolist(),desired_ray=direction.tolist(),
                position_error_m=position_error,angular_error_rad=angular_error,
                initialization_roll_policy=policy,jaw_gravity_cosine=alignment,
                initial_robot_contacts=contacts,static_placeholder_target_excluded=True,
                eligible=position_error<=.002 and angular_error<=.01 and roll_ok,
                motion_collision_stability_and_task_acceptance=False)
            alternatives.append(row);rows.append(row)
        eligible=[r for r in alternatives if r['eligible']]
        if eligible:
            chosen=min(eligible,key=lambda r:(r['position_error_m'],r['angular_error_rad'],r['seed_index']))
            selected.append(chosen)
    write_new(root/'results.json',dict(schema=1,criteria=reference(args.criteria),
        seeds=reference(args.joint_seeds),attempts=rows,selected=selected,
        maximum_attempts=21,actual_attempts=len(rows),real_mj_step_calls=0,
        initialization_roll_policy=policy,
        initial_jaw_gravity_cosine_limit=.01 if policy=='horizontal_jaw_axis_v1' else None,
        all_original_dynamic_checks_still_required=True,
        object_truth_delivered_to_algorithm=False,production_algorithm_executed=False,
        world_initialization_only=True,automatic_resampling=False))
    write_new(root/'joint_poses.json',[r['joint_positions_rad'] for r in selected])
    print(json.dumps(dict(attempts=len(rows),eligible_initial_poses=len(selected),real_mj_step_calls=0)))


if __name__=='__main__':
    main()
