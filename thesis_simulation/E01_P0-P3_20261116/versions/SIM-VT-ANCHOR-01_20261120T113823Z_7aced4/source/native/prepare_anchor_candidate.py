"""Compute and independently check ONE frozen historical optic transport, without stepping."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from freeze_anchor_sources import row
from pilot01_readonly import CONF, REUSE, Native, Preview, ispass, need, write

STATE_SHA='ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
MODEL_SHA='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
ARM=tuple(f'Joint{i}' for i in range(1,7))
NAMES=ARM+('left_finger','right_finger')
NO_STEP_POLICY=dict(native_ik_solve_budget_s=2.8, optical_fk_position_agreement_limit_m=.001,
                    optical_fk_rotation_agreement_limit_rad=.008726646259971648,
                    center_visibility_required=True, source_start_fcl=True, native_solution_fcl=True,
                    require_active_support=True, freeze_cad_geometry=True, change_robot_qpos_six_only=True)


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as file:
        for chunk in iter(lambda:file.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_bytes())


def lock(ref):
    p=Path(ref['path'])
    need(sha(p)==ref['sha256'],'Frozen historical input differs: '+str(p))
    return p


def pose(np, position, rotation):
    result=np.eye(4)
    result[:3,:3]=np.asarray(rotation)
    result[:3,3]=np.asarray(position)
    need(result.shape==(4,4) and np.isfinite(result).all() and 
         np.max(np.abs(result[:3,:3].T@result[:3,:3]-np.eye(3)))<1e-9 and 
         abs(float(np.linalg.det(result[:3,:3]))-1)<1e-9,'Not a rigid right-handed pose')
    return result


def orientation_error(np, a, b):
    return math.acos(float(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)*.5,-1,1)))


def quaternion_matrix(np, q):
    w,x,y,z=map(float,q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def historical(np, candidate):
    refs=candidate['references']
    files={k:lock(ref) for k,ref in refs.items()}
    i=candidate['frame_id']
    s=row(files['state_table'],i)
    a=row(files['annotation'],i)
    infer=row(files['inference_history'],i)
    need(s['frame_id']==a['frame_id']==infer['frame_id']==i and 
         s['step']==a['step']==infer['step']==candidate['source_step'] and
         s['timestamp_sim']==a['timestamp_sim']==infer['time_s']==candidate['source_time_s'],
         'Frame, source step and original receipt time do not join')
    need(s['camera_id']==a['camera_id']=='unknown_rgbd' and s['object_pose_gt']==a['object_pose_gt'] and 
         a['camera_pose']['position_m']==s['camera_pose']['position_m'] and
         a['camera_pose']['rotation_to_base_optical']==s['camera_pose']['R_world_from_optical'] and
         not a['camera_mount_changed_for_render'] and not a['physics_changed_for_render'],
         'Historical optical pose and state views differ')
    need(infer['prediction_scheduled'] and infer['detection_status']=='detected' and infer['target_prediction_agrees'],
         'Source is not an archived positive')
    with np.load(files['state_array'],allow_pickle=False) as states:
        time=states['time']
        q=states['qpos']; v=states['qvel'];ctrl=states['ctrl']
        need(time[i]==s['timestamp_sim'] and np.asarray(s['qpos']).tobytes()==q[i].tobytes() and
             np.asarray(s['qvel']).tobytes()==v[i].tobytes() and np.asarray(s['ctrl']).tobytes()==ctrl[i].tobytes(),
             'Historical raw state array and indexed frame joint state differ')
    obj=s['object_pose_gt']
    camera=s['camera_pose']
    need(s['qpos'][8:11]==obj['position_m'] and s['qpos'][11:15]==obj['quaternion_wxyz'],
         'Historical object pose does not match saved free joint')
    return pose(np,obj['position_m'],quaternion_matrix(np,obj['quaternion_wxyz'])),           pose(np,camera['position_m'],camera['R_world_from_optical'])


def front_fov(np, preview, optical):
    k=preview.k
    local=(preview.corners-optical[:3,3])@optical[:3,:3]
    center=(preview.target_center-optical[:3,3])@optical[:3,:3]
    z=local[:,2]
    cx=k[0]*center[0]/center[2]+k[2]
    cy=k[1]*center[1]/center[2]+k[3]
    u=k[0]*local[:,0]/z+k[2]
    v=k[1]*local[:,1]/z+k[3]
    near,far=preview.camera_range
    ok=bool((near<z).all() and (z<far).all() and 0<=cx<k[4] and 0<=cy<k[5])
    return dict(pass_center_visibility=ok,center_optical_xyz_m=center.tolist(),
                pixel_center_uv=[float(cx),float(cy)],projected_box_uvuv=[float(u.min()),float(v.min()),float(u.max()),float(v.max())],
                frustum_clips_box=bool(min(u)<0 or max(u)>=k[4] or min(v)<0 or max(v)>=k[5]),
                frozen_intrinsics=k)


def mj_collision(mj, m, data):
    by_body={i:mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,i) or str(i) for i in range(m.nbody)}
    records=[]
    for i in range(data.ncon):
        x=data.contact[i]
        bodies=[by_body[int(m.geom_bodyid[i])] for i in (x.geom1,x.geom2)]
        records.append(dict(bodies=bodies,dist=float(x.dist),efc_address=int(x.efc_address),
            allowed=(bodies[0]==bodies[1] or set(bodies)=={'detected_support','diagnostic_target'})))
    return dict(source='original compiled MuJoCo single-state mj_forward',ncon=int(data.ncon),pairs=records,
                unexpected_contact_count=sum(not x['allowed'] for x in records),
                active_target_support_count=sum(x['efc_address']>=0 and
                    set(x['bodies'])=={'detected_support','diagnostic_target'} for x in records))


def run(args):
    os.environ['MUJOCO_GL']='disable'
    sys.path.insert(0,str(REUSE/'.runtime/mujoco-3.2.3'))
    import numpy as np
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','Original private namespace required')
    prefix=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    prior=read(args.p1_receipt)
    need(prior['status']=='P1_CONTRASTS_PASS' and prior['next_candidate_screen_authorized_by_p1'],
         'P1 historical positive reproduction has not passed')
    source_path=args.root/'evidence/observed_start.json'
    model_path=args.root/'models/frozen_scene/model.xml'
    need(sha(source_path)==STATE_SHA and sha(model_path)==MODEL_SHA,'Frozen current state/model differs')
    cfg=read(args.candidates)
    need(cfg['candidate_max']==3 and len(cfg['candidates'])==3 and 1<=args.candidate<=3,'Candidate outside prior scope')
    cand=cfg['candidates'][args.candidate-1]
    need(cand['order']==args.candidate,'Candidate source order differs')
    write(prefix/'candidate_geometry_policy.json',NO_STEP_POLICY)
    receipt=dict(status='CANDIDATE_GEOMETRY_BLOCKED',model_sha256=MODEL_SHA,source_sha256=STATE_SHA,
        candidate_id=cand['candidate_id'],candidate_sources_sha256=sha(args.candidates),
        p1_reproduction_sha256=sha(args.p1_receipt),candidate_history=cand,physics_steps=0,ctrl_writes=0,
        native_plan_queries=0,diagnostic_only=True,hardware_connected=False)
    try:
        hist_WTO,hist_WTC=historical(np,cand)
        source=read(source_path)
        need(source['source_step']==228 and source['simulation_time_s']==.45600000000000035 and
             source['model_sha256']==MODEL_SHA,'Wrong observed chapter')
        world=next(x for x in source['world_objects'] if x['id']=='diagnostic_target')
        current_WTO=np.asarray(world['transform']).reshape(4,4)
        O_T_C=np.linalg.inv(hist_WTO)@hist_WTC
        goal_WTC=current_WTO@O_T_C
        matrix_map=dict(historical_W_T_O=hist_WTO.tolist(),historical_W_T_C=hist_WTC.tolist(),
                    historical_O_T_C=O_T_C.tolist(),current_W_T_O=current_WTO.tolist(),
                    goal_W_T_C=goal_WTC.tolist(),camera_direction='T_base_from_color_optical')
        write(prefix/'historic_pose_transport.json',matrix_map)
        pr=Preview(model_path,source)
        mj,m,d=pr.mj,pr.model,pr.data
        axis=np.diag([1.,-1.,-1.])
        starting_WTC=pose(np,pr.start_pos,pr.start_rot@axis)
        native=Native(args,model_path,source_path,prefix)
        start=native.request('actual_source','check')
        need(ispass(start['start_valid']) and ispass(start['valid']),'Existing measurement start rejected by native FCL')
        start_tool=np.asarray(start['tool0_transform'],dtype=float).reshape(4,4)
        tool_TC=np.linalg.inv(start_tool)@starting_WTC
        goal_tool=goal_WTC@np.linalg.inv(tool_TC)
        details=dict(active_start_W_T_C=starting_WTC.tolist(),native_start_W_T_tool0=start_tool.tolist(),
            measured_model_tool0_T_C=tool_TC.tolist(),goal_W_T_tool0=goal_tool.tolist(),
            mount_method='native tool0 and measured optical camera FK at same source robot state, independently checked after IK')
        write(prefix/'native_goal_transform.json',details)
        seed=native.request('candidate_kdl_ik','ik',target=goal_tool.flatten().tolist(),
                            timeout_sec=NO_STEP_POLICY['native_ik_solve_budget_s'])
        if not all(ispass(seed.get(k)) for k in ('start_valid','solved','valid')):
            raise ValueError('ORIGINAL_KDL_COLLISION_CHECKED_IK_NOT_AVAILABLE')
        q=np.asarray([float(x) for x in seed['solution']],dtype=np.float64)
        need(q.shape==(6,) and np.isfinite(q).all(),'Native IK is not finite six-axis q')
        readback=seed['solution_full_state_readback']
        need(all(float(readback[n])==source['qpos'][j] for j,n in enumerate(NAMES[6:],6)),
             'Native IK modified measured bilateral fingers')
        # One same-scene static dense-state checker invocation. Verify sampler's test
        # count without duplicating this probe as a second motion reference.
        guard=native.request('ik_fcl_with_source','verify_references',
                             reference_positions=[source['qpos'][:6],q.tolist()])
        need(ispass(guard.get('verified')) and len(guard['reference_checks'])==2,
             'Native FCL did not independently check static source and solved candidate')
        solved=guard['reference_checks'][1]
        need(ispass(solved['valid']) and np.asarray(solved['positions'],float).tobytes()==q.tobytes(),
             'FCL checked pose differs from IK solution')
        receipt.update(ik_solution_arm_qpos_rad=q.tolist(),
            native_mechanical_and_fcl_ok=True,native_candidate_self_distance_m=float(solved['self_distance_m']),
            native_candidate_world_distance_m=float(solved['world_distance_m']),
            native_candidate_world_pair=[solved['world_pair_1'],solved['world_pair_2']])
        p,R=pr.pose(q)
        camera_WTC=pose(np,p,R@axis)
        dp=float(np.linalg.norm(camera_WTC[:3,3]-goal_WTC[:3,3]))
        dR=orientation_error(np,camera_WTC,goal_WTC)
        fov=front_fov(np,pr,camera_WTC)
        receipt.update(camera_goal_position_error_m=dp,camera_goal_rotation_error_rad=dR,
                       camera_fov=fov,candidate_verified_W_T_C=camera_WTC.tolist())
        need(dp<=NO_STEP_POLICY['optical_fk_position_agreement_limit_m'] and
             dR<=NO_STEP_POLICY['optical_fk_rotation_agreement_limit_rad'],
             'NATIVE_IK_MUJOCO_OPTICAL_ACK_DISAGREEMENT')
        need(fov['pass_center_visibility'],'CANDIDATE_TARGET_NOT_FRONT_AND_CENTER_IN_IMAGE')
        # Forward fills contact data in the independent preview MjData and never integrates.
        # Export the original full vector with ONLY the six prescribed diagnostic qpos changed.
        state=np.asarray(source['state'],dtype=np.float64).copy()
        state[1+pr.qaddresses]=q
        mj.mj_setState(m,d,state,mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(m,d)
        collision=mj_collision(mj,m,d)
        receipt.update(mujoco_static_contact=collision)
        need(collision['unexpected_contact_count']==0 and collision['active_target_support_count']>0,
             'COMPILED_MUJOCO_PREVIEW_NONCONTACT_OR_ACTIVE_SUPPORT_REJECTED')
        nonrobot=np.asarray(d.qpos)[~np.isin(np.arange(m.nq),pr.qaddresses)]
        need(nonrobot.tobytes()==np.asarray(source['qpos'],dtype=float)[~np.isin(np.arange(m.nq),pr.qaddresses)].tobytes() and
             np.asarray(d.ctrl).tobytes()==np.asarray(source['ctrl'],dtype=float).tobytes() and
             np.asarray(d.qvel).tobytes()==np.asarray(source['qvel'],dtype=float).tobytes(),
             'Diagnostic stage changed carton, fingers, velocities or reference')
        state_rel=write(prefix/'candidate_state.json',dict(kind='isolated_diagnostic_pose_no_robot_execution',
            candidate_id=cand['candidate_id'],source_sha256=STATE_SHA,model_sha256=MODEL_SHA,
            source_step=source['source_step'],simulation_time_s=source['simulation_time_s'],
            continuation_of=source['run_id'],source_group_id=source['source_group_id'],state_spec=source['state_spec'],
            state=state.tolist(),qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist(),
            camera_world_pos_m=camera_WTC[:3,3].tolist(),camera_world_rotation=camera_WTC[:3,:3].tolist(),
            camera_name='unknown_rgbd',camera_axes='optical x right y down z forward',
            historical_source_step=cand['source_step'],historical_source_time_s=cand['source_time_s'],
            physics_steps=0,world_objects=source['world_objects'],dynamics_permission=False))
        receipt.update(status='CANDIDATE_GEOMETRY_PASS',candidate_state_sha256=sha(state_rel),
            candidate_state_path=state_rel.name,historical_pose_transform_sha256=sha(prefix/'historic_pose_transport.json'),
            native_ik_receipt_sha256=sha(prefix/'candidate_kdl_ik_result.json'),
            native_fcl_receipt_sha256=sha(prefix/'ik_fcl_with_source_result.json'),
            native_source_receipt_sha256=sha(prefix/'actual_source_result.json'))
    except (ValueError, KeyError, TimeoutError) as error:
        receipt.update(reason=str(error))
    write(prefix/'candidate_geometry_receipt.json',receipt)
    print(json.dumps({k:v for k,v in receipt.items() if k in ('status','candidate_id','reason','physics_steps',
        'native_candidate_self_distance_m','native_candidate_world_distance_m',
        'camera_goal_position_error_m','camera_goal_rotation_error_rad')},ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--native',type=Path,required=True)
    p.add_argument('--p1-receipt',type=Path,required=True)
    p.add_argument('--candidates',type=Path,required=True)
    p.add_argument('--candidate',type=int,required=True)
    p.add_argument('--config',type=Path,default=CONF)
    run(p.parse_args())
