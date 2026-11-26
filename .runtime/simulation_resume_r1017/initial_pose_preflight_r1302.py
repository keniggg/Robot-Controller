"""Two frozen private initializations; initialization/forward only, no stepping.

A model/geometry eligibility check is not optical, motion or task acceptance.
Run only in the existing kernel-isolated process with a source-bound criteria.
"""
import argparse
import itertools
import json
import math
import os
from pathlib import Path
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W));sys.path.insert(0,str(W/'tools'))
from simulation_validation.evidence import checked_path,reference,write_new

CASES=[dict(case_id='B',world_translation_m=[0.,.010,0.],world_z_rotation_deg=0.),
       dict(case_id='C',world_translation_m=[0.,0.,0.],world_z_rotation_deg=10.)]
COUNTS=dict(real_mj_step_calls=0,blocked_step_attempts=0,mj_forward_calls=0)


def need(condition,reason):
    if not condition:raise ValueError(reason)


def execute(criteria_path,criteria_sha256,output):
    began=time.monotonic()
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','kernel-isolated preflight required')
    criteria_ref=reference(criteria_path)
    need(criteria_ref['sha256']==criteria_sha256,'frozen criteria SHA differs')
    cfg=json.loads(checked_path(criteria_ref).read_bytes())
    need(cfg.get('schema')==1 and cfg.get('kind')=='bounded_initial_pose_geometric_preflight',
         'explicit private geometric criteria required')
    need(cfg.get('cases')==CASES and cfg.get('initial_aperture_m')==.05
         and cfg.get('maximum_mj_step_calls')==0 and cfg.get('only_initialization_and_forward') is True,
         'exact two-case zero-step factors required')
    frozen=json.loads(checked_path(cfg['source_manifest']).read_bytes())
    need(reference(os.environ['INTEGRATED_SOURCE_MANIFEST'])==cfg['source_manifest'],
         'actual isolated source manifest differs')
    own=reference(__file__)
    need(frozen['canonical_source_sha256'].get(own['path'])==own['sha256'],
         'preflight executable not source-bound')
    original_ref=cfg['original_initial_scene'];original=json.loads(checked_path(original_ref).read_bytes())
    need(original.get('center_and_visibility_preflight_passed') is True
         and original.get('grasp_executed') is False,'original private initialization required')
    world_ref=cfg['world_object'];world=json.loads(checked_path(world_ref).read_bytes())
    need(original.get('world_object_configuration')==world_ref,'original world binding differs')
    manifest_ref=cfg['model_manifest'];manifest_path=checked_path(manifest_ref)
    scene=manifest_path.parent;manifest=json.loads(manifest_path.read_bytes())
    need(manifest_path.name=='manifest.json' and manifest.get('mujoco_version')=='3.2.3',
         'exact complete scene manifest required')
    files=manifest.get('files');need(type(files) is dict and 'model.xml' in files,'scene file inventory absent')
    actual_files={p.relative_to(scene).as_posix() for p in scene.rglob('*') if p.is_file()}
    need(actual_files==set(files)|{'manifest.json'},'scene has missing or unlisted files')
    file_refs={}
    for name,sha in files.items():
        rel=Path(name)
        need(not rel.is_absolute() and '..' not in rel.parts and name==rel.as_posix(),
             'noncanonical scene inventory path')
        path=scene/rel
        need(not path.is_symlink() and path.resolve(strict=True)==path,'scene file symlink/replacement')
        file_refs[name]=reference(checked_path(dict(path=str(path),sha256=sha)))
    need(file_refs['model.xml']['sha256']==manifest['model_sha256'],'original model SHA differs')
    from simulation_validation.a_dynamic_model import load_engine
    from simulation_validation.centered_scene_catalog import intrinsics,project
    from simulation_validation.world_object import bounding_half_extents,validate
    mj,np,_engine=load_engine()
    originals={name:getattr(mj,name) for name in ('mj_step','mj_step1','mj_step2')}
    def blocked(*args,**kwargs):
        COUNTS['blocked_step_attempts']+=1
        raise RuntimeError('physical stepping forbidden in initial-pose preflight')
    for name in originals:setattr(mj,name,blocked)
    try:
        model=mj.MjModel.from_xml_path(str(scene/'model.xml'))
        need(model.opt.timestep==.002 and int(manifest['state_spec'])==8191
             and int(mj.mj_stateSize(model,8191))==int(manifest['state_size'])==140,
             'original timestep/integration layout differs')
        need((model.nq,model.nv,model.nu)==(15,14,8),'original complete model layout differs')
        names=['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
        joints=np.asarray([mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n) for n in names],dtype=int)
        actuators=np.asarray([mj.mj_name2id(model,mj.mjtObj.mjOBJ_ACTUATOR,n+'_act') for n in names],dtype=int)
        need(np.all(joints>=0) and np.all(actuators>=0),'original eight-axis names absent')
        need([mj.mj_id2name(model,mj.mjtObj.mjOBJ_JOINT,int(j)) for j in joints]==names,
             'original joint name resolution changed')
        q=np.asarray(original['initial_arm_joint_positions_rad'],dtype=float)
        base_pos=np.asarray(original['private_object_position_m'],dtype=float)
        base_quat=np.asarray(original['private_object_quaternion_wxyz'],dtype=float)
        need(q.shape==(6,) and base_pos.shape==(3,) and base_quat.shape==(4,)
             and np.isfinite(q).all() and np.isfinite(base_pos).all() and np.isfinite(base_quat).all()
             and abs(float(np.linalg.norm(base_quat))-1.)<=1e-8,'finite original private pose required')
        limited=model.jnt_limited[joints[:6]]
        limits=model.jnt_range[joints[:6]]
        need(np.all(limited) and np.all(q>=limits[:,0]) and np.all(q<=limits[:,1]),'original arm limit failure')
        finger=np.asarray([-.025,.025])
        need(np.all(finger>=model.jnt_range[joints[-2:],0])
             and np.all(finger<=model.jnt_range[joints[-2:],1])
             and np.all(finger>=model.actuator_ctrlrange[actuators[-2:],0])
             and np.all(finger<=model.actuator_ctrlrange[actuators[-2:],1]),'50mm opening mapping exceeds unchanged ranges')
        target=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
        support=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'detected_support')
        palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
        geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
        camera=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
        free=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,'diagnostic_target_free')
        need(min(target,support,palm,geom,camera,free)>=0
             and model.geom_bodyid[geom]==target
             and model.jnt_type[free]==mj.mjtJoint.mjJNT_FREE,'original camera/world/freejoint names differ')
        a=int(model.jnt_qposadr[free]);half=bounding_half_extents(mj,np,model,geom)
        need(np.allclose(2*half,np.asarray(validate(world)),rtol=0,atol=1e-15),
             'compiled private primitive dimensions differ from bound world')
        k=intrinsics(scene)
        physical_fields=('body_mass','body_inertia','geom_size','geom_friction','geom_solref','geom_solimp',
                         'jnt_range','eq_data','eq_solref','eq_solimp','actuator_ctrlrange','actuator_forcerange')
        physical_before={name:getattr(model,name).copy() for name in physical_fields}
        expected_mount=None

        def evaluate(case_id,translation,yaw_deg):
            nonlocal expected_mount
            yaw=math.radians(yaw_deg);quat=np.empty(4)
            mj.mju_mulQuat(quat,np.asarray([math.cos(yaw/2),0.,0.,math.sin(yaw/2)]),base_quat)
            pos=base_pos+np.asarray(translation,dtype=float)
            row=dict(schema=1,case_id=case_id,seed=original.get('seed'),original_initial_scene=original_ref,
                original_model_manifest=manifest_ref,world_object_configuration=world_ref,
                private_nominal_dimensions_m=(2*half).tolist(),object_support_axis=original.get('object_support_axis'),
                initial_arm_joint_positions_rad=q.tolist(),initial_finger_joint_names=names[-2:],
                initial_finger_joint_positions_m=finger.tolist(),requested_initial_aperture_m=.05,
                private_object_position_m=pos.tolist(),private_object_quaternion_wxyz=quat.tolist(),
                world_translation_m=list(translation),world_z_rotation_deg=yaw_deg,
                first_rejection=None,center_and_visibility_preflight_passed=False,
                motion_and_supplemental_reachability='not_evaluated',optical_sensor_accepted=False,
                grasp_executed=False,grasp_success=None,full_task_success=None,hardware_connected=False,
                object_truth_to_algorithm=False,real_mj_step_calls=0,blocked_step_attempts=0)
            data=mj.MjData(model);mj.mj_resetData(model,data)
            initial=model.qpos0.copy()
            initial[model.jnt_qposadr[joints]]=np.r_[q,finger]
            initial[a:a+3]=pos;initial[a+3:a+7]=quat
            data.qpos[:]=initial                 # Exactly one initialization assignment; never stepping.
            data.ctrl[actuators]=np.r_[q,finger]
            try:
                mj.mj_forward(model,data);COUNTS['mj_forward_calls']+=1
                need(data.time==0. and np.array_equal(data.qpos,initial),'forward advanced time or modified initial qpos')
                need(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(),'nonfinite initial state')
                parent=np.eye(4);parent[:3,:3]=data.xmat[palm].reshape(3,3);parent[:3,3]=data.xpos[palm]
                camera_world=np.eye(4);camera_world[:3,:3]=data.cam_xmat[camera].reshape(3,3);camera_world[:3,3]=data.cam_xpos[camera]
                mount=np.linalg.inv(parent)@camera_world
                if expected_mount is None:expected_mount=mount.copy()
                error=float(np.max(np.abs(mount-expected_mount)))
                row['camera_mount_max_abs_deviation_from_A']=error
                row['camera_wrist_mount_transform']=mount.tolist()
                need(error<=1e-10,'CAMERA_WRIST_MOUNT_CHANGED')
                axial=-float(((data.geom_xpos[geom]-data.cam_xpos[camera])@data.cam_xmat[camera].reshape(3,3))[2])
                row['target_axial_distance_m']=axial
                need(.07<=axial<=.50,'OUTSIDE_D405_NOMINAL_BENCHMARK_RANGE')
                corners=np.asarray(list(itertools.product((-1.,1.),repeat=3)))*half
                points=corners@data.geom_xmat[geom].reshape(3,3).T+data.geom_xpos[geom]
                pixels=project(np,points,data.cam_xpos[camera],data.cam_xmat[camera].reshape(3,3),k)
                center=project(np,data.geom_xpos[geom:geom+1],data.cam_xpos[camera],data.cam_xmat[camera].reshape(3,3),k)[0]
                row.update(actual_center_pixel=center.tolist(),projected_bbox_px=[pixels.min(axis=0).tolist(),pixels.max(axis=0).tolist()])
                reserve=np.asarray([k['width'],k['height']])
                need(np.all(pixels>=reserve*.10) and np.all(pixels<=reserve*.90),'OBJECT_OUTSIDE_IMAGE_RESERVE')
                bad=[]
                for ct in data.contact:
                    bodies={int(model.geom_bodyid[ct.geom1]),int(model.geom_bodyid[ct.geom2])}
                    if bodies=={target,support}:continue
                    if ct.dist<-.0001:bad.append(dict(geom1=int(ct.geom1),geom2=int(ct.geom2),distance_m=float(ct.dist)))
                row['initial_collision_rejections']=bad
                need(not bad,'INITIAL_SCENE_COLLISION')
                ids=np.empty(1,dtype=np.int32)
                ray=data.geom_xpos[geom]-data.cam_xpos[camera];ray/=np.linalg.norm(ray)
                shift=float(model.vis.map.znear*model.stat.extent)
                distance=mj.mj_ray(model,data,data.cam_xpos[camera]+shift*ray,ray,None,1,-1,ids)
                row['visibility_ray']=dict(optical_near_shift_m=shift,hit_distance_m=float(distance),
                    hit_geom_id=int(ids[0]),hit_body_id=int(model.geom_bodyid[ids[0]]) if int(ids[0])>=0 else None)
                need(distance>=0 and int(ids[0])>=0 and int(model.geom_bodyid[ids[0]])==target,
                     'TARGET_OCCLUDED_OUTSIDE_OPTICAL_NEAR_REGION')
                need(COUNTS['blocked_step_attempts']==0 and data.time==0.,'step guard/time contract violated')
                row['center_and_visibility_preflight_passed']=True
            except (ValueError,RuntimeError) as exc:row['first_rejection']=str(exc)
            row.update(simulation_time_sec=float(data.time),blocked_step_attempts=COUNTS['blocked_step_attempts'],
                       initial_qpos_assignments=1,model_parameters_unchanged=all(np.array_equal(getattr(model,n),v) for n,v in physical_before.items()))
            need(row['model_parameters_unchanged'],'forward changed physical model fields')
            state=np.empty(mj.mj_stateSize(model,8191));mj.mj_getState(model,data,state,8191)
            return row,dict(state=state.tolist(),state_spec=8191,simulation_time_sec=float(data.time),
                            real_mj_step_calls=0,initialization_only=True)

        baseline,_=evaluate('A_reference_only',[0.,0.,0.],0.)
        rows=[]
        for case in CASES:
            row,state=evaluate(case['case_id'],case['world_translation_m'],case['world_z_rotation_deg'])
            directory=output/case['case_id'];directory.mkdir()
            write_new(directory/'initial_state.json',state);row['initial_state']=reference(directory/'initial_state.json')
            write_new(directory/'results.json',row);rows.append(row)
        passed=baseline['center_and_visibility_preflight_passed'] and all(r['center_and_visibility_preflight_passed'] for r in rows)
        passed=bool(passed and COUNTS['blocked_step_attempts']==0)
        need(reference(manifest_path)==manifest_ref and all(reference(scene/n)==ref for n,ref in file_refs.items()),
             'input scene changed during preflight')
        return dict(schema=1,kind='bounded_zero_step_initial_pose_geometry',criteria=criteria_ref,
            source_manifest=cfg['source_manifest'],source=own,model_manifest=manifest_ref,model_files=file_refs,
            original_initial_scene=original_ref,world_object_configuration=world_ref,model_parameters_unchanged=True,
            actual_joint_names=names,model_dimensions=dict(nq=model.nq,nv=model.nv,nu=model.nu),
            state_spec=8191,state_size=int(mj.mj_stateSize(model,8191)),calibration=k,
            baseline_A=baseline,cases=rows,all_preflights_passed=passed,
            case_results=[dict(case_id=r['case_id'],passed=r['center_and_visibility_preflight_passed'],
                               first_rejection=r['first_rejection'],result=reference(output/r['case_id']/'results.json')) for r in rows],
            first_rejections=[dict(case_id=r['case_id'],reason=r['first_rejection']) for r in rows if r['first_rejection']],
            **COUNTS,full_grasp_trials=0,full_task_success=None,grasp_success_rate=None,
            optical_sensor_accepted=False,hardware_connected=False,object_truth_to_algorithm=False,
            wall_sec=time.monotonic()-began,
            scope='private initial geometry only; actual RGB-D admission and complete task remain untested')
    finally:
        for name,value in originals.items():setattr(mj,name,value)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--criteria',type=Path,required=True)
    p.add_argument('--criteria-sha256',required=True);args=p.parse_args()
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:result=execute(args.criteria,args.criteria_sha256,output)
    except Exception as exc:
        result=dict(schema=1,kind='bounded_zero_step_initial_pose_geometry',all_preflights_passed=False,
            failure=dict(type=type(exc).__name__,message=str(exc)),**COUNTS,
            full_grasp_trials=0,full_task_success=None,hardware_connected=False,optical_sensor_accepted=False)
    write_new(output/'results.json',result)
    print(json.dumps({k:result.get(k) for k in ('all_preflights_passed','real_mj_step_calls',
        'blocked_step_attempts','mj_forward_calls','failure')},ensure_ascii=False))
    return 0 if result.get('all_preflights_passed') is True else 1


if __name__=='__main__':raise SystemExit(main())
