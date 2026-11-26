"""Seeded A initial-pose catalog: fully visible objects across interior regions.

Private world-generation/kinematic preflight only, not a grasp planner and not
an end-to-end test. Object truth is never delivered to production algorithms.
"""
import argparse
import itertools
import json
import math
import os
from pathlib import Path
import uuid
import xml.etree.ElementTree as ET

from .a_dynamic_model import prepare
from .evidence import reference, write_new


def intrinsics(scene):
    element=ET.parse(scene/'model.xml').find(".//camera[@name='unknown_rgbd']")
    w,h=map(int,element.get('resolution').split())
    fx,fy=map(float,element.get('focal').split());px,py=map(float,element.get('principal').split())
    return dict(width=w,height=h,fx=fx*w,fy=fy*h,cx=w/2-px*w-.5,cy=py*h+h/2-.5)


def place_from_pixel(np, camera_position, camera_rotation, calibration, pixel, height):
    u,v=pixel;k=calibration
    ray=camera_rotation@np.array([(u-k['cx'])/k['fx'],-(v-k['cy'])/k['fy'],-1.])
    if ray[2]>=-1e-8:raise ValueError('CAMERA_NOT_LOOKING_AT_SUPPORT')
    distance=(height-camera_position[2])/ray[2]
    if not .10<=distance<=2.:raise ValueError('TARGET_OUTSIDE_SENSOR_RANGE')
    return camera_position+distance*ray


def interior_region(index):
    """Nine image regions, not nine grasp priors. Whole-object margins checked later."""
    return (index%3,index//3%3)


def sample_pose(np, seed, group, original, limits):
    """Independent streams keep a rejection or a longer batch from shifting samples."""
    rng=np.random.default_rng(np.random.SeedSequence([seed,0,group]))
    if group==0:return original.copy()
    if group%2:return original+rng.uniform(-.35,.35,6)
    return rng.uniform(limits[:,0],limits[:,1])


def sample_placement(np, seed, index, k):
    rng=np.random.default_rng(np.random.SeedSequence([seed,1,index]))
    column,row=interior_region(index)
    pixel=np.array([(.20+.30*column+rng.uniform(-.025,.025))*k['width'],
                    (.20+.30*row+rng.uniform(-.025,.025))*k['height']])
    # Across each three pose groups every region sees all three resting faces.
    # index % 3 alone would perfectly confound resting face with image column.
    face=(column+row+index//9)%3
    return pixel,face,float(rng.uniform(-math.pi,math.pi))


def project(np, points, camera_position, camera_rotation, k):
    camera=(points-camera_position)@camera_rotation
    z=-camera[:,2]
    if np.any(z<=0):raise ValueError('TARGET_BEHIND_CAMERA')
    return np.column_stack([k['fx']*camera[:,0]/z+k['cx'],k['cy']-k['fy']*camera[:,1]/z])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--static-scene',type=Path,required=True);p.add_argument('--static-zip',type=Path,required=True)
    p.add_argument('--seed',type=int,default=20261105);p.add_argument('--count',type=int,choices=range(1,1801),default=54)
    p.add_argument('--nominal-camera-registration',type=Path)
    p.add_argument('--measured-camera-configuration',type=Path)
    p.add_argument('--joint-poses',type=Path,help='optional explicit list of six joint angles in radians')
    p.add_argument('--world-object',type=Path,
        help='private <=40mm box configuration; world generation only')
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('isolated geometry preflight required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);run_id='mujoco-'+uuid.uuid4().hex
    c=prepare(output,args.static_scene,args.static_zip,run_id,'mimic_adjacent_implicit',.045)
    if args.nominal_camera_registration:
        from .nominal_camera import install
        install(c,args.nominal_camera_registration)
    if args.measured_camera_configuration:
        from .measured_camera import install
        install(c,args.measured_camera_configuration)
    if args.world_object:
        from .world_object import install
        install(c,args.world_object)
    mj,np,model=c['mj'],c['np'],c['model'];data=mj.MjData(model);k=intrinsics(c['scene'])
    if not 0<=args.seed<2**32:raise ValueError('seed must be uint32')
    original=c['targets'][:6].copy();limits=model.jnt_range[c['joints'][:6]]
    if args.joint_poses:
        supplied=np.asarray(json.loads(args.joint_poses.read_text()),float)
        if supplied.ndim!=2 or supplied.shape[1]!=6 or not 1<=len(supplied)<=7 or not np.isfinite(supplied).all():
            raise ValueError('explicit poses must be 1..7 finite six-angle vectors, each tested in nine regions')
        poses=[q.copy() for q in supplied for _ in range(9)]
    else:
        groups=[sample_pose(np,args.seed,index,original,limits)
                for index in range((args.count+8)//9)]
        poses=[groups[i//9].copy() for i in range(args.count)]
    criteria=dict(whole_object_image_interior_fraction=[.10,.90],region_grid=[3,3],
        center_required=False,image_edge_reserve_fraction=.10,physical_aperture_limit_m=.05,
        robot_initial_penetration_tolerance_m=.0001,seed=args.seed,
        scope='kinematic scene eligibility only; no IK, supplemental-view, task or grasp acceptance',
        sampling='each pose crosses nine interior image regions; alternating local +/-0.35rad and whole joint ranges; no replacement of rejected samples',
        sample_streams='SeedSequence([seed,0,pose_group]) and [seed,1,case_index]; no rejection-dependent RNG consumption',
        face_assignment='Latin rotation over image column, row and pose group; no fixed column/face pairing',
        benchmark_camera_axial_range_m=[.07,.50],range_source='https://www.realsenseai.com/products/stereo-depth-camera-d405/',
        range_scope='nominal D405 benchmark sampling, not a changed production safety gate; out-of-range cases retained separately',
        object_truth_to_algorithm=False,initial_pose_source=reference(args.joint_poses) if args.joint_poses else None)
    criteria['world_object_configuration']=reference(args.world_object) if args.world_object else None
    criteria['nominal_camera_registration']=(reference(args.nominal_camera_registration)
        if args.nominal_camera_registration else None)
    criteria['measured_camera_configuration']=(reference(args.measured_camera_configuration)
        if args.measured_camera_configuration else None)
    write_new(output/'configuration_criteria.json',criteria)
    camera=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
    target=c['target_id'];geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    if args.world_object:
        from .world_object import bounding_half_extents
        private_half=bounding_half_extents(mj,np,model,geom)
    else:
        private_half=model.geom_size[geom].copy()
    joint=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,'diagnostic_target_free');a=int(model.jnt_qposadr[joint])
    rows=[];mount_errors=[];expected_mount=None
    for index,q in enumerate(poses):
        pixel,axis,yaw=sample_placement(np,args.seed,index,k)
        case=dict(schema=1,case_id='centered_%03d'%index,seed=args.seed,initial_arm_joint_positions_rad=np.asarray(q).tolist(),
            pose_group=index//9,image_region=list(interior_region(index)),
            requested_pixel=pixel.tolist(),object_support_axis=axis,private_requested_yaw_rad=yaw,
            private_nominal_dimensions_m=(2*private_half).tolist(),
            world_object_configuration=reference(args.world_object) if args.world_object else None,
            first_rejection=None,center_and_visibility_preflight_passed=False,
            motion_and_supplemental_reachability='not_evaluated',optical_sensor_accepted=False,
            grasp_executed=False,grasp_success=None,real_mj_step_calls=0)
        directory=output/case['case_id'];directory.mkdir()
        try:
            if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):raise ValueError('INITIAL_JOINT_LIMIT')
            mj.mj_resetData(model,data)
            for j,value in zip(c['joints'],list(q)+[-.0225,.0225]):data.qpos[model.jnt_qposadr[j]]=value
            mj.mj_forward(model,data)
            palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
            parent=np.eye(4);parent[:3,:3]=data.xmat[palm].reshape(3,3);parent[:3,3]=data.xpos[palm]
            camera_world=np.eye(4);camera_world[:3,:3]=data.cam_xmat[camera].reshape(3,3);camera_world[:3,3]=data.cam_xpos[camera]
            mount=np.linalg.inv(parent)@camera_world
            if expected_mount is None:expected_mount=mount.copy()
            error=float(np.max(np.abs(mount-expected_mount)));mount_errors.append(error)
            if error>1e-10:raise ValueError('CAMERA_WRIST_MOUNT_CHANGED')
            half=private_half
            center=place_from_pixel(np,data.cam_xpos[camera],data.cam_xmat[camera].reshape(3,3),k,pixel,float(half[axis]))
            axial=-float(((center-data.cam_xpos[camera])@data.cam_xmat[camera].reshape(3,3))[2])
            case['target_axial_distance_m']=axial
            if not .07<=axial<=.50:raise ValueError('OUTSIDE_D405_NOMINAL_BENCHMARK_RANGE')
            tilt=([math.sqrt(.5),0,math.sqrt(.5),0] if axis==0 else
                [math.sqrt(.5),math.sqrt(.5),0,0] if axis==1 else [1,0,0,0])
            data.qpos[a:a+3]=center
            mj.mju_mulQuat(data.qpos[a+3:a+7],np.array([math.cos(yaw/2),0,0,math.sin(yaw/2)]),np.array(tilt))
            mj.mj_forward(model,data)
            corners=np.array(list(itertools.product((-1,1),repeat=3)))*half
            points=corners@data.xmat[target].reshape(3,3).T+data.xpos[target]
            pixel_center=project(np,data.xpos[target:target+1],data.cam_xpos[camera],data.cam_xmat[camera].reshape(3,3),k)[0]
            pixels=project(np,points,data.cam_xpos[camera],data.cam_xmat[camera].reshape(3,3),k)
            case.update(private_object_position_m=data.xpos[target].tolist(),private_object_quaternion_wxyz=data.xquat[target].tolist(),
                object_support_axis=axis,actual_center_pixel=pixel_center.tolist(),
                center_projection_error_px=float(np.linalg.norm(pixel_center-pixel)),projected_bbox_px=[pixels.min(axis=0).tolist(),pixels.max(axis=0).tolist()])
            if not (np.all(pixels>=np.array([k['width'],k['height']])*.10) and np.all(pixels<=np.array([k['width'],k['height']])*.90)):
                raise ValueError('OBJECT_OUTSIDE_IMAGE_RESERVE')
            bad=[]
            support=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'detected_support')
            for ct in data.contact:
                ids={int(model.geom_bodyid[ct.geom1]),int(model.geom_bodyid[ct.geom2])}
                if ids=={target,support}:continue
                if ct.dist<-.0001:bad.append(dict(geom1=int(ct.geom1),geom2=int(ct.geom2),distance_m=float(ct.dist)))
            case['initial_collision_rejections']=bad
            if bad:raise ValueError('INITIAL_SCENE_COLLISION')
            # Visibility from outside the unresolved optical housing, separate
            # from the optical-sensor gate. Never use this as optics acceptance.
            ids=np.empty(1,np.int32);shift=float(model.vis.map.znear*model.stat.extent)
            ray=data.xpos[target]-data.cam_xpos[camera];ray/=np.linalg.norm(ray)
            distance=mj.mj_ray(model,data,data.cam_xpos[camera]+shift*ray,ray,None,1,-1,ids)
            if distance<0 or int(model.geom_bodyid[ids[0]])!=target:raise ValueError('TARGET_OCCLUDED_OUTSIDE_OPTICAL_NEAR_REGION')
            case['center_and_visibility_preflight_passed']=True
            state=np.empty(mj.mj_stateSize(model,c['spec']));mj.mj_getState(model,data,state,c['spec'])
            write_new(directory/'initial_state.json',dict(state=state.tolist(),state_spec=int(c['spec']),simulation_time_sec=0.,real_mj_step_calls=0))
        except ValueError as exc:case['first_rejection']=str(exc)
        write_new(directory/'results.json',case);rows.append(case)
    from collections import Counter
    result=dict(schema=1,run_id=run_id,seed=args.seed,cases=rows,real_mj_step_calls=0,
        valid_centered_initializations=sum(r['center_and_visibility_preflight_passed'] for r in rows),
        placement_policy='whole object visible with 10% image border reserve; no center-only gate',
        camera_mount_max_abs_deviation=max(mount_errors) if mount_errors else None,
        camera_mount_fixed=True,initial_pose_groups=len(poses)//9,
        first_rejections=dict(Counter(r['first_rejection'] for r in rows if r['first_rejection'])),
        full_grasp_trials=0,grasp_success_rate=None,hardware_connected=False,
        unknown_task_first_blocker=('nominal_optics_not_yet_render_validated' if args.nominal_camera_registration
                                    else 'optical_origin_occlusion_unresolved'),
        next_required_checks=['accepted virtual RGB-D','original supplemental-view and motion planning','physical execution feedback'])
    write_new(output/'results.json',result)
    (output/'events.jsonl').write_text(''.join(json.dumps(dict(event='initialization_evaluated',**r))+'\n' for r in rows))
    print(json.dumps({k:v for k,v in result.items() if k!='cases'},ensure_ascii=False))
    return 0


if __name__=='__main__':raise SystemExit(main())
