"""Bind freshly integrated state, solved support, camera FK, and geometry rasters."""
import json
import math
import os
from pathlib import Path
import sys

# child_bootstrap uses runpy; the isolated child script directory is explicit.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from launch_initial import ROOT, SETTLE, read, reference, save, sha
ONLINE = ROOT.parent / "SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526"
from prepare_independent import local_module


INIT=ROOT/'configs/independent_init_scene.json'
SETTLED=ROOT/'raw/independent_settled'
SETTLED_STATE=SETTLED/'physically_settled_initial_state.json'
SETTLING_RESULT=SETTLED/'settling_result.json'
CAMERA_GEOMETRY=ROOT/'audit/init/independent_camera_geometry/camera_geometry_receipt.json'


def main():
    dest=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise ValueError('INDEPENDENT_SETTLED_READBACK_REQUIRES_ORIGINAL_ISOLATION')
    source=read(SETTLED_STATE)
    settling=read(SETTLING_RESULT)
    iso=read(SETTLED/'isolation_result.json')
    if (source['passed'] is not True or settling['status']!='CHARACTERIZATION_PASS'
            or settling['passed'] is not True or settling['snapshot']!=reference(SETTLED_STATE)
            or source['source_trajectory']!=reference(SETTLED/'trajectory.jsonl')
            or settling['motion_permission'] is not False or settling['original_worker_formal_trial'] is not False
            or not iso['passed'] or iso['returncode']!=0 or not iso['sandbox']['private_namespace_verified']
            or any(iso[k] for k in ('source_changed','import_violations','boundary_attempts'))):
        raise ValueError('FRESH_ORIGINAL_SETTLING_QUALIFICATION_MISSING')
    plan=read(INIT)
    if source['source_group_id']!=plan['source_group_id'] or source['source_run_id']!=ROOT.name+'_independent_settled':
        raise ValueError('FRESH_SETTLING_SOURCE_ID_MISMATCH')
    s=read(CAMERA_GEOMETRY)
    for dep in (SETTLED_STATE,SETTLING_RESULT,CAMERA_GEOMETRY):
        if not dep.is_file():
            raise FileNotFoundError(dep)
    v=local_module('independent_settled_vision_environment',ONLINE/'source/worktree/simulation_validation/observation_pilot_vision.py')
    cfg=v.prepare_vision_runtime(ONLINE/'configs/observation_vision.json')
    v.use_local_caches(dest)
    import cv2
    import mujoco as mj
    import numpy as np
    from simulation_validation.appearance_support import WorktopAppearance
    from simulation_validation.cad_aperture import CadAperture
    from simulation_validation.research_carton_characterization import Capture
    from simulation_validation.research_carton_settling import _audit_pair, _check_platform, _row
    from simulation_validation.research_fixed_fixture import validate_static_geometry
    from simulation_validation.trajectory_component import motion_contact_failure

    model_path=ROOT/'models/frozen_scene/model.xml'
    initial_path=ROOT/'configs/independent_init_settling_policy.json'
    policy=read(initial_path)
    p=SETTLE/'configs/settling_policy.json'
    original=read(p)
    guard=original['parent_guard']
    if policy['parent_guard']!=guard or sha(Path(guard['path']))!=guard['sha256']:
        raise ValueError('ORIGINAL_REQUIRED_PARENT_GUARD_PATH_OR_SHA_CHANGED')
    diff={k for k in policy if policy[k]!=original.get(k)}
    if diff!={'source_group_id','initial_scene','fresh_reset_geometry','fixture'}:
        raise ValueError('ORIGINAL_MUJOCO_SETTLING_THRESHOLDS_CHANGED')
    actual_fixture_path=Path(policy['fixture']['path'])
    if sha(actual_fixture_path)!=policy['fixture']['sha256']:
        raise ValueError('FRESH_FIXTURE_SOURCE_CHANGED')
    geom=ROOT/'evidence/geometry_envelope.json'
    if sha(model_path)!=source['model_sha256'] or cfg['model_sha256']!=source['model_sha256'] or mj.__version__!='3.2.3':
        raise ValueError('INITIAL_READBACK_WRONG_FROZEN_MODEL')
    model=mj.MjModel.from_xml_path(str(model_path))
    data=mj.MjData(model)
    integrated=mj.mjtState.mjSTATE_INTEGRATION
    x=np.asarray(source['state'],np.float64)
    if x.shape!=(146,) or source['state_spec']!=int(integrated) or not np.isfinite(x).all():
        raise ValueError('INDEPENDENT_VECTOR_MISSING')
    mj.mj_setState(model,data,x,integrated)
    restore=np.empty_like(x)
    mj.mj_getState(model,data,restore,integrated)
    if not np.array_equal(x.view(np.uint64),restore.view(np.uint64)):
        raise ValueError('FRESH_STATE_READBACK_NOT_BIT_EXACT')
    mj.mj_forward(model,data)
    names=[f'Joint{i}' for i in range(1,7)]+['left_finger','right_finger']
    j=[model.joint(name).id for name in names]
    a=[model.actuator(name+'_act').id for name in names]
    qa,va = model.jnt_qposadr[j], model.jnt_dofadr[j]
    target,support,palm=(model.body(name).id for name in ('diagnostic_target','detected_support','Link6'))
    finger=[model.body(name).id for name in ('Link7','Link8')]
    meshes=[]
    for f in finger:
        parts=[]
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g])!=f or (not model.geom_contype[g] and not model.geom_conaffinity[g]):
                continue
            md=int(model.geom_dataid[g])
            start,count=int(model.mesh_vertadr[md]),int(model.mesh_vertnum[md])
            parts.append((g,model.mesh_vert[start:start+count].copy()))
        meshes.append(parts)
    aperture=CadAperture(mj,np,model,palm,finger,meshes,data)
    c=dict(mj=mj,np=np,model=model,joints=j,actuators=a,targets=data.ctrl.copy(),
           target_id=target,manifest={'model_sha256':source['model_sha256']},
           research_fixed_fixture=read(actual_fixture_path))
    fixture=validate_static_geometry(c,data)
    expected=read(SETTLED/'characterization_preflight.json')['fixture_geometry']
    if fixture!=expected:
        raise ValueError('INDEPENDENT_FROZEN_INSTALL_PAIR_CHANGED')
    pairs=[]
    for row in data.contact:
        g1,g2=int(row.geom1),int(row.geom2)
        b1,b2=(int(model.geom_bodyid[g]) for g in (g1,g2))
        force=np.empty(6)
        mj.mj_contactForce(model,data,len(pairs),force)
        pairs.append(dict(body1=model.body(b1).name or 'world',body2=model.body(b2).name or 'world',
            geom1=g1,geom2=g2,distance_m=float(row.dist),position_m=row.pos.tolist(),
            normal_contact_frame=row.frame[:3].tolist(),force_torque_contact_frame=force.tolist(),
            normal_force_n=float(force[0]),target_support={b1,b2}=={target,support},
            target_finger=target in (b1,b2) and any(f in (b1,b2) for f in finger),
            efc_address=int(row.efc_address)))
    roles=_audit_pair(c,data); up=-model.opt.gravity/np.linalg.norm(model.opt.gravity)
    baseline=dict(pos=data.xpos[target].copy(),quat=data.xquat[target].copy(),ctrl=data.ctrl.copy(),targets=c['targets'],
                  mocap_pos=data.mocap_pos.copy(),mocap_quat=data.mocap_quat.copy())
    last=_row(c,data,pairs,roles,up,lambda:aperture.measure(data),baseline,policy,source['source_step'])
    checks=Capture(c,data,roles,policy,geom)
    checks.annotate(last,data)
    error=_check_platform(c,data,last,None,None,baseline,policy,motion_contact_failure)
    error=error or checks.static_failure(last,data,support_required=True)
    if error or not last['active_support']:
        raise ValueError('FRESH_SETTLED_RECONSTRUCTION_REJECTED:'+str(error))
    terminal=settling['terminal_observation']
    for field in ('target_pos_m','target_quaternion_wxyz','support_penetration_m','opening_m','robot_qpos','robot_qvel'):
        if field=='opening_m':
            if abs(last[field]-terminal[field])>1e-14:
                raise ValueError('FRESH_SETTLED_TERMINAL_APERTURE_MISMATCH')
        elif last[field]!=terminal[field]:
            raise ValueError('FRESH_SETTLED_TERMINAL_MISMATCH:'+field)
    if (last['linear_speed_m_s']>original['terminal_linear_speed_max_m_s']
            or last['angular_speed_rad_s']>original['terminal_angular_speed_max_rad_s']):
        raise ValueError('FRESH_SETTLED_TERMINAL_SPEED_FAILED')
    world=[]
    for name,geometry_name in [('diagnostic_target','target_obb'),('observed_support','fixed_base_mount_geom'),
                    ('carton_work_support','carton_work_support_geom')]:
        g=model.geom(geometry_name).id
        t=np.eye(4)
        t[:3,:3]=data.geom_xmat[g].reshape(3,3)
        t[:3,3]=data.geom_xpos[g]
        world.append(dict(id=name,type='box',size=(2*model.geom_size[g]).tolist(),transform=t.ravel().tolist()))
    tj=model.joint('diagnostic_target_free').id
    tq,tv=int(model.jnt_qposadr[tj]),int(model.jnt_dofadr[tj])
    if data.time!=source['source_simulated_seconds']:
        raise ValueError('FRESH_SETTLED_SOURCE_CLOCK_MISMATCH')
    source_id=sha(SETTLED_STATE)
    integration_sha=__import__('hashlib').sha256(x.astype('<f8').tobytes()).hexdigest()
    snapshot=dict(source_step=source['source_step'],state_spec=source['state_spec'],state=source['state'],
        qpos=source['qpos'],qvel=source['qvel'],ctrl=source['ctrl'],act=data.act.tolist(),
        physical_reset_snapshot_id=source_id,initialization_group_id=plan['initialization_group_id'],
        source_group_id=plan['source_group_id'],physical_source_group_id=plan['source_group_id'],
        rollout_id=plan['rollout_id'],source_run_id=source['source_run_id'],run_id=source['source_run_id'],continuation_of=source['source_run_id'],
        simulated_seconds=float(data.time),simulation_time_s=float(data.time),source_time_s=float(data.time),
        elapsed_simulation_s=float(data.time),step=source['source_step'],is_independent_source_group=True,
        camera_condition_id=plan['camera_condition_id'],model_sha256=source['model_sha256'],
        object_instance_id='CARTON_REAL_001_FROZEN_PROXY',
        carton_free_qpos=data.qpos[tq:tq+7].tolist(),carton_free_qvel=data.qvel[tv:tv+6].tolist(),
        robot_named_qpos=dict(zip(names,data.qpos[qa].tolist())),robot_named_qvel=dict(zip(names,data.qvel[va].tolist())),
        world_objects=world,fresh_state_sha256=source_id,integration_f64le_sha256=integration_sha)
    renderer_ref=cfg['dependencies']['renderer']
    renderer=v.load_frozen('independent_settled_frozen_geometry_renderer',renderer_ref)
    cap=renderer.Capture(mj,model,data,cv2)
    appearance=WorktopAppearance(cap,ROOT/'configs/appearances/D.json',model_path,renderer_ref['path'])
    appearance.before_render()
    rgb,depth,_overview,projected,visible,metadata=cap.capture()
    cap.close()
    previous=s['previous']
    prior_rot=np.asarray(previous['camera_pose']['rotation_to_base_optical'])
    current_rot=np.asarray(metadata['camera_pose']['rotation_to_base_optical'])
    translation=(np.asarray(metadata['camera_pose']['position_m'])
                 -np.asarray(previous['camera_pose']['position_m']))
    degrees=math.degrees(math.acos(float(np.clip((np.trace(prior_rot.T@current_rot)-1)/2,-1,1))))
    if degrees<=0 or metadata['visible_area_px']<.9*previous['visible_area_px'] or (metadata['fov_coverage_ratio'] or 0.)<.98:
        raise ValueError('FRESH_SETTLED_CAMERA_OUTSIDE_FROZEN_GEOMETRY')
    for k in ('fx','fy','cx','cy','width','height','depth_unit','pixel_convention'):
        if metadata['camera_intrinsics'][k]!=previous['camera_intrinsics'][k]:
            raise ValueError('FRESH_SETTLED_CAMERA_INTRINSICS_CHANGED:'+k)
    assets={}
    for label,arr in (('projected',projected),('visible',visible),('depth',depth)):
        target_path=dest/f'settled_{label}.npy'
        with target_path.open('xb') as f:
            np.save(f,arr,allow_pickle=False)
        assets[label]=reference(target_path)
    png=dest/'settled_RGB.png'
    if not cv2.imwrite(str(png),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)):
        raise RuntimeError('FRESH_SETTLED_RGB_WRITE_FAILED')
    assets['rgb']=reference(png)
    current=dict(camera_condition_id=plan['camera_condition_id'],camera_displacement_m=translation.tolist(),
        camera_translation_m=float(np.linalg.norm(translation)),rotation_difference_deg=degrees,
        fov_crop_fraction=1-metadata['fov_coverage_ratio'],assets=assets,**metadata)
    cam_idx=model.camera(cfg['camera_name']).id
    snapshot.update(camera_world_pos_m=data.cam_xpos[cam_idx].tolist(),
                    camera_world_rotation_3x3=data.cam_xmat[cam_idx].reshape(3,3).tolist(),
                    camera_optical_rotation_to_base=metadata['camera_pose']['rotation_to_base_optical'])
    save(dest/'observed_start.json',snapshot)
    save(dest/'camera_settled_receipt.json',dict(status='PASS',selected=current,previous=previous,
        registered_geometry=reference(CAMERA_GEOMETRY),model=reference(model_path),appearance=reference(ROOT/'configs/appearances/D.json'),
        raw_frozen_state=reference(SETTLED_STATE),prepared_snapshot=reference(dest/'observed_start.json'),
        original_geometry_thresholds=reference(geom),settling_receipt=reference(SETTLING_RESULT),
        fixture_geometry=fixture,fresh_complete_state_bit_exact=True,original_reconstructed_stationary_guard_passed=True,
        terminal_feedback=last,independent_group=plan['initialization_group_id'],
        preparation_steps=source['source_step'],new_mj_step_calls=0,new_yolo_calls=0,new_formal_attempts=0,
        parent_snapshot_id=sha(dest/'observed_start.json'),camera_condition_id=plan['camera_condition_id'],
        physical_source_group_id=plan['source_group_id'],rollout_id=plan['rollout_id'],
        terminal_guard_agreement_fields=['target_pos_m','target_quaternion_wxyz','support_penetration_m','opening_m','robot_qpos','robot_qvel'],
        image_scope='geometry-only selection and evidence; no YOLO preflight or formal detector initialization',
        candidate_selection_independent_of_detector=True))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
