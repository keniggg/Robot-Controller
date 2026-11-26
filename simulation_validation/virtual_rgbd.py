"""Private MuJoCo world producer. Publishes only sensor packets to algorithms."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
import uuid
import xml.etree.ElementTree as ET

from .evidence import reference, write_new
from .regular_box_scenarios import WORKSPACE, DEFAULT_CONTRACT_SOURCE, validate_case, prepare_generated_context


def graphics():
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2')
    sys.path[:0]=[str(WORKSPACE/'simulation_validation/vendor/pyopengl_3_1_7'),str(WORKSPACE/'.runtime/mujoco-3.2.3')]
    import mujoco
    if mujoco.__version__!='3.2.3':raise RuntimeError('MuJoCo 3.2.3 is required')
    return mujoco


def camera_model(c):
    """Attach the virtual camera using robot-only fixed-frame calibration."""
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    np,mj,backend,engine=(c[k] for k in ('np','mujoco','backend','engine'))
    fk=SerialUrdfFk(c['urdf'].read_text(),engine.ARM_JOINT_NAMES)
    data=mj.MjData(c['model']);mj.mj_forward(c['model'],data)
    palm=np.eye(4);palm[:3,3]=data.xpos[c['meta']['orientation_body']]
    palm[:3,:3]=data.xmat[c['meta']['orientation_body']].reshape(3,3)
    palm_tool=np.linalg.inv(palm)@fk([0.]*6)
    # Camera_link forward/left/up -> MuJoCo camera right/up/backward.
    conversion=np.eye(4);conversion[:3,:3]=[[0,0,-1],[-1,0,0],[0,1,0]]
    mount=palm_tool@c['mount']@conversion
    q=engine._matrix_to_quat_xyzw(mount[:3,:3]); camera=c['contract']['source']['camera']
    w,h=camera['width'],camera['height']
    root=ET.fromstring((c['bundle']/'model.xml').read_text())
    body=root.find(".//body[@name='Link6']")
    if body is None:raise ValueError('bound Link6 body required')
    ET.SubElement(body,'camera',dict(name='unknown_rgbd',mode='fixed',
        pos=' '.join(map(str,mount[:3,3])),quat=' '.join(map(str,[q[3],q[0],q[1],q[2]])),
        resolution=f'{w} {h}',sensorsize='1 1',
        focal=f"{camera['fx']/w} {camera['fy']/h}",
        principal=f"{(w/2-camera['cx']-.5)/w} {(camera['cy']+.5-h/2)/h}",ipd='0'))
    visual=root.find('visual')
    if visual is None:visual=ET.SubElement(root,'visual')
    global_element=visual.find('global')
    if global_element is None:global_element=ET.SubElement(visual,'global')
    global_element.set('offwidth',str(w));global_element.set('offheight',str(h))
    path=c['bundle']/'model.xml';path.write_text(ET.tostring(root,encoding='unicode'))
    model=mj.MjModel.from_xml_path(str(path))
    # Camera/render additions must not change mechanics or contact parameters.
    for field in ('body_mass','body_inertia','body_pos','body_quat','geom_pos','geom_quat','geom_size',
                  'geom_friction','geom_solref','geom_solimp','jnt_range','actuator_gainprm','actuator_biasprm'):
        if not np.array_equal(getattr(c['model'],field),getattr(model,field)):
            raise ValueError('sensor attachment changed physical model: '+field)
    c.update(model=model,meta=backend._model_meta(model),palm_tool=palm_tool,camera_conversion=conversion)
    c['manifest']['model_sha256']=reference(path)['sha256']
    c['manifest']['files']['model.xml']=c['manifest']['model_sha256']
    c['manifest'].update(view_label='Unknown-object sensor experiment; no grasp/lift executed',
        virtual_camera='unknown_rgbd',model_scope='full CAD, prescribed stationary arm, actual object/finger dynamics')
    return model


def sensor_pose(c,data):
    np=c['np'];camera_id=c['mujoco'].mj_name2id(c['model'],c['mujoco'].mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
    t=np.eye(4);t[:3,3]=data.cam_xpos[camera_id];t[:3,:3]=data.cam_xmat[camera_id].reshape(3,3)
    return t@c['camera_conversion'].T


def projection_check(c,data,depth,pose):
    """Independent ray/renderer agreement, without exposing ray IDs to consumer."""
    np,mj=c['np'],c['mujoco'];camera=c['contract']['source']['camera'];errors=[];gid=np.empty(1,np.int32)
    near=float(c['model'].vis.map.znear*c['model'].stat.extent);clipped_hits=[]
    for v in range(24,camera['height']-24,47):
        for u in range(24,camera['width']-24,53):
            vector=pose[:3,:3]@np.array([1.,-(u-camera['cx'])/camera['fx'],-(v-camera['cy'])/camera['fy']])
            factor=float(np.linalg.norm(vector));vector/=factor
            distance=mj.mj_ray(c['model'],data,pose[:3,3].copy(),vector,None,1,-1,gid)
            if 0<distance/factor<near:
                clipped_hits.append(dict(body=
                    mj.mj_id2name(c['model'],mj.mjtObj.mjOBJ_BODY,int(c['model'].geom_bodyid[gid[0]])),
                    axial_distance_m=float(distance/factor)))
            # OpenGL clips the ray at its near plane. Match that domain for
            # numerical projection validation; report nearer occluders too.
            shift=near*factor
            distance=mj.mj_ray(c['model'],data,pose[:3,3]+shift*vector,vector,None,1,-1,gid)
            if distance>=0:distance+=shift
            if distance>0 and 0<float(depth[v,u])<2.:
                errors.append(abs(float(depth[v,u])-distance/factor))
    if not errors:raise ValueError('no overlapping ray/render depth samples')
    return dict(samples=len(errors),median_error_m=float(np.median(errors)),p95_error_m=float(np.percentile(errors,95)),
        max_error_m=float(max(errors)),tolerance_m=.001,passed=bool(np.percentile(errors,95)<=.001),
        near_clip_m=near,nearer_physical_occluders=clipped_hits,
        optical_origin_occlusion_unresolved=bool(clipped_hits))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',type=Path,required=True);p.add_argument('--run-id',required=True)
    p.add_argument('--contract-source',type=Path,default=DEFAULT_CONTRACT_SOURCE)
    p.add_argument('--frames',type=int,default=1,choices=(1,))
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('isolated world producer required')
    if not 1<=args.frames<=10:raise ValueError('bounded sensor capture required')
    if not args.run_id.startswith('mujoco-') or uuid.UUID(args.run_id[7:]).hex!=args.run_id[7:]:raise ValueError('new run identity required')
    case=validate_case(json.loads(args.case.read_bytes()));output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    mj=graphics();c=prepare_generated_context(output,case,args.run_id,args.contract_source)
    np=c['np'];model=camera_model(c);backend=c['backend'];meta=c['meta'];data=mj.MjData(model)
    backend._apply_joint_state(model,data,c['payload'],meta);backend._apply_gripper_inner_gap(model,data,.05,meta)
    c['engine']._apply_dynamic_scene_state(model,data,meta,c['engine']._dynamic_scene_state(c['payload']))
    mj.mj_forward(model,data)
    write_new(output/'private_scene_truth.json',case)
    from .experiment_capture import Recorder
    from .unknown_packet import load_packet
    from OpenGL import GL
    import cv2
    rec=Recorder(c,False);rec.begin(0);rec.set_phase('stationary_virtual_rgbd_no_grasp')
    camera=c['contract']['source']['camera'];frames=[];render_ns=0;packet_io_ns=0;checks=[]
    qref=c['contract']['current_joint_positions'];epoch_ns=time.time_ns()
    begin=time.perf_counter_ns();cpu=time.process_time_ns()
    try:
        # Settle at the actual initial reference using the existing prescribed
        # arm controller. Object state evolves through every actual mj_step.
        for step in range(100):
            start=time.perf_counter_ns()
            backend._set_arm_qpos(model,data,meta['arm_joints'],qref,actuator_ids=meta['arm_actuators'])
            rec.controller_ns+=time.perf_counter_ns()-start
            rec.controller_calls['_set_arm_qpos']=rec.controller_calls.get('_set_arm_qpos',0)+1
            rec.step(model,data)
        rec.finish(dict(simulation_ok=None,lift_success=None,lift_tested=False,contact_success=None,
            failure_code=None,phase='sensor_capture_only'),time.perf_counter_ns()-begin,time.process_time_ns()-cpu)
        mj.mj_forward(model,data)
        with mj.Renderer(model,camera['height'],camera['width']) as renderer:
            renderer_name=GL.glGetString(GL.GL_RENDERER).decode()
            for index in range(args.frames):
                # Separate exposures require actual advancing physics. These
                # additional steps are raw-recorded, never duplicate sequence.
                if index:
                    raise ValueError('multiple exposures require separate timed executions; use --frames 1 for current producer')
                started=time.perf_counter_ns();renderer.update_scene(data,camera='unknown_rgbd')
                rgb=renderer.render().copy();renderer.enable_depth_rendering();depth=renderer.render().copy();renderer.disable_depth_rendering()
                render_ns+=time.perf_counter_ns()-started
                pose=sensor_pose(c,data);check=projection_check(c,data,depth,pose);checks.append(check)
                directory=output/'public_sensor';directory.mkdir()
                bgr=np.ascontiguousarray(rgb[:,:,::-1]);raw=np.where(np.isfinite(depth)&(depth>0)&(depth<2.),np.rint(depth/camera['depth_scale']),0)
                raw=np.clip(raw,0,65535).astype(np.uint16)
                io=time.perf_counter_ns()
                np.savez_compressed(directory/'sensor.npz',color_bgr=bgr,depth_raw=raw,
                    joint_positions=np.array([data.qpos[model.jnt_qposadr[j]] for j in meta['arm_joints']]),
                    T_base_camera_link=pose,T_tool_camera_link=c['mount'])
                packet=dict(schema=1,run_id=args.run_id,sequence=index,stamp_ns=epoch_ns+round(float(data.time)*1e9),
                    simulation_time_sec=float(data.time),frame_id='camera_link',camera=camera,
                    joint_names=list(c['engine'].ARM_JOINT_NAMES),arrays_sha256=reference(directory/'sensor.npz')['sha256'],
                    time_source='actual_mujoco_time_with_declared_session_epoch')
                write_new(directory/'sensor.json',packet);load_packet(directory)
                cv2.imwrite(str(output/'camera_rgb.png'),bgr)
                np.save(output/'depth_m.npy',depth,allow_pickle=False)
                packet_io_ns+=time.perf_counter_ns()-io
                frames.append(dict(sensor=reference(directory/'sensor.json'),arrays=reference(directory/'sensor.npz')))
        write_new(c['bundle']/'frames.json',rec.frames)
        c['manifest']['files']['frames.json']=reference(c['bundle']/'frames.json')['sha256']
        c['manifest']['recorded_frames_scope']='actual stationary support preparation; no grasp'
        write_new(c['bundle']/'manifest.json',c['manifest'])
        result=dict(schema=1,run_id=args.run_id,kind='real_mujoco_sensor_capture',mujoco_version=mj.__version__,
            real_mj_step_calls=len(rec.step_ns),metrics=rec.executions[-1]['metrics'],renderer=renderer_name,
            render_wall_sec=render_ns/1e9,sensor_serialization_io_wall_sec=packet_io_ns/1e9,
            camera_checks=checks,sensor_acceptance=all(x['passed'] and not x['optical_origin_occlusion_unresolved'] for x in checks),packets=frames,
            current_object_position_world_m=data.xpos[meta['object_body']].tolist(),
            private_ground_truth=reference(output/'private_scene_truth.json'),hardware_connected=False,
            grasp_executed=False,lift_tested=False,full_task_end_to_end=False,
            producer_epoch_utc_ns=epoch_ns)
        write_new(output/'results.json',result)
        (output/'analysis_summary.md').write_text('实际 MuJoCo 物理步进及虚拟相机采集；没有执行抓取或抬升。\n\n'+json.dumps(checks,indent=2)+'\n')
        (output/'events.jsonl').write_bytes((output/'events.worker.jsonl').read_bytes())
        print(json.dumps(dict(run_id=args.run_id,sensor_acceptance=result['sensor_acceptance'],camera_checks=checks,renderer=renderer_name)),flush=True)
        if not result['sensor_acceptance']:raise RuntimeError('camera projection/depth check failed; do not deliver to algorithm')
    finally:
        rec.trace.close();rec.events.close()


if __name__=='__main__':main()
