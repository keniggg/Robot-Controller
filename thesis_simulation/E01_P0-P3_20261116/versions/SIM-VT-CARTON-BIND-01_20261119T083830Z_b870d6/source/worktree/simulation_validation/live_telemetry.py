"""Read-only measured telemetry and actual virtual-camera renders for display."""
import base64
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from .evidence import reference


def joint_rows(context, data):
    mj, model = context['mj'], context['model']
    return [dict(name=mj.mj_id2name(model,mj.mjtObj.mjOBJ_JOINT,joint),
                 kind='slide' if int(model.jnt_type[joint])==int(mj.mjtJoint.mjJNT_SLIDE) else 'hinge',
                 position=float(data.qpos[model.jnt_qposadr[joint]]),
                 velocity=float(data.qvel[model.jnt_dofadr[joint]]),
                 command=float(data.ctrl[act]),effort=float(data.actuator_force[act]))
            for joint,act in zip(context['joints'],context['actuators'])]


def task_status(phase, *, camera_accepted=False, nominal_camera=False):
    holding = 'running' if phase == 'gravity_hold' else ('not_started' if phase == 'initialized' else 'stopped')
    camera_label = 'CAD 名义 RGB-D 几何检查' if nominal_camera else 'RGB-D 光学验收'
    optical_note = ('名义相机通过只适用于理想仿真；不代表真实手眼标定已验收'
                    if camera_accepted and nominal_camera else
                    '本会话虚拟 RGB-D 尚未通过算法输入检查')
    return dict(kind='A_dynamics_component',current_phase=phase,autonomous_grasp_started=False,
                summary='动力学持位与显示验收；尚未执行抓取',
                stages=[dict(id='model',label='A 模型已装载',status='completed'),
                        dict(id='hold',label='持位／显示检查',status=holding),
                        dict(id='sensor',label=camera_label,status='completed' if camera_accepted else 'blocked'),
                        dict(id='perception',label='未知物体感知',status='not_started'),
                        dict(id='supplement',label='补视与路径规划',status='not_started'),
                        dict(id='approach',label='接近与下降',status='not_started'),
                        dict(id='close',label='闭合与夹持',status='not_started'),
                        dict(id='lift',label='抬升与保持',status='not_started')],
                blockers=[optical_note,
                          '隔离的完整生产任务状态机与规划/执行闭环尚未接通'])


class CameraTelemetry:
    """Render only; never mj_step, change model geometry or expose RGB-D to control."""
    def __init__(self, context, output, sample_hz=5., record_sensor_stream=False, sensor_fault=None,
                 render_session=None):
        self.sample_hz=float(sample_hz)
        if not math.isfinite(self.sample_hz) or not 0.<self.sample_hz<=120.:
            raise ValueError('finite bounded virtual sensor rate required')
        self.c=context;self.output=Path(output);self.directory=self.output/'rgbd'
        self.directory.mkdir()
        import cv2
        self.cv2=cv2
        self.epoch_ns=time.time_ns();self.remote_renderer=None;self.renderer=None
        self.render_data=None
        self.carton_scene_option=None
        if context.get('research_carton_scene'):
            if render_session:
                raise ValueError('carton research capture requires local rendering')
            mj=context['mj']
            self.carton_scene_option=mj.MjvOption()
            self.carton_scene_option.geomgroup[4]=1
            self.carton_scene_option.geomgroup[5]=0
            self.carton_scene_option.skingroup[3]=1
            self.carton_scene_option.flags[mj.mjtVisFlag.mjVIS_SKIN]=True
        if render_session:
            from .render_channel import RemoteRenderer
            self.remote_renderer=RemoteRenderer(context,output,render_session,self.epoch_ns)
            self.renderer_name=self.remote_renderer.renderer_name
        else:
            self.renderer=context['mj'].Renderer(context['model'],489,653)
            from OpenGL import GL
            self.renderer_name=GL.glGetString(GL.GL_RENDERER).decode()
        self.frame_index=0;self.next_time=0.;self.last_cycle=None;self.latest=None
        self.render_ns=0;self.encoding_ns=0;self.disk_ns=0;self.check=None
        self.depth_reference_frames=0;self.depth_npy_duplicate_bytes_avoided=0
        self.packet=None
        self.stream=None
        if record_sensor_stream:
            from .sensor_stream import SensorStream
            self.stream=SensorStream(self.output/'public_sensor_stream',context['manifest']['run_id'])
        self.fault=self.derived_stream=None
        if sensor_fault:
            if not record_sensor_stream:
                raise ValueError('sensor stress requires both original and derived recordings')
            from .sensor_fault import SensorFault
            self.fault=SensorFault(sensor_fault,self.output/'sensor_fault',context['manifest']['run_id'])
            self.derived_stream=SensorStream(self.output/'derived_sensor_stream',context['manifest']['run_id'])

    def update(self, data, cycle, sequence, force=False, capture_monotonic_ns=None):
        if not force and cycle==self.last_cycle and data.time+1e-12<self.next_time:
            return self.latest
        c=self.c;mj,np,model=c['mj'],c['np'],c['model']
        if self.carton_scene_option is not None:
            source_step=c.get('research_capture_physical_step')
            if type(source_step) is not int or source_step<0:
                raise ValueError('carton research exposure requires an actual worker step')
            source_monotonic_ns=time.monotonic_ns()
        before=np.empty(c['manifest']['state_size']);mj.mj_getState(model,data,before,c['spec'])
        tick=time.perf_counter_ns()
        if self.remote_renderer:
            rgb,depth=self.remote_renderer.capture(data,cycle,sequence,self.frame_index,
                capture_monotonic_ns=capture_monotonic_ns)
            self.renderer_name=self.remote_renderer.renderer_name
        else:
            if self.carton_scene_option is None:
                self.renderer.update_scene(data,camera='unknown_rgbd')
            else:
                self.renderer.update_scene(data,camera='unknown_rgbd',scene_option=self.carton_scene_option)
            rgb=self.renderer.render().copy();self.renderer.enable_depth_rendering()
            depth=self.renderer.render().copy();self.renderer.disable_depth_rendering()
        if self.carton_scene_option is not None:
            render_complete_monotonic_ns=time.monotonic_ns()
        self.render_ns+=time.perf_counter_ns()-tick
        after=np.empty_like(before);mj.mj_getState(model,data,after,c['spec'])
        if not np.array_equal(before,after):raise RuntimeError('RENDERER_CHANGED_PHYSICS_STATE')
        if self.remote_renderer:
            from .render_state import restore_render_state
            if self.render_data is None:self.render_data=mj.MjData(model)
            # Optical checks and public camera poses use the same actual-state
            # render replica as Windows, without recomputing the live solver.
            restore_render_state(mj,model,self.render_data,before,c['spec'])
            data=self.render_data
        if self.check is None:
            from .virtual_rgbd import projection_check
            from .evidence import write_new
            element=ET.parse(c['scene']/'model.xml').find(".//camera[@name='unknown_rgbd']")
            w,h=map(int,element.get('resolution').split());focal=list(map(float,element.get('focal').split()))
            principal=list(map(float,element.get('principal').split()))
            camera=dict(width=w,height=h,fx=focal[0]*w,fy=focal[1]*h,
                        cx=w/2-principal[0]*w-.5,cy=principal[1]*h+h/2-.5)
            cid=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
            pose=np.eye(4);pose[:3,3]=data.cam_xpos[cid];pose[:3,:3]=data.cam_xmat[cid].reshape(3,3)
            conversion=np.eye(4);conversion[:3,:3]=[[0,0,-1],[-1,0,0],[0,1,0]]
            self.check=projection_check(dict(np=np,mujoco=mj,model=model,contract=dict(source=dict(camera=camera))),data,depth,pose@conversion.T)
            if c.get('nominal_camera'):
                from .nominal_camera import validate_near_optics
                self.check['nominal_optical_model']=validate_near_optics(c,data,pose@conversion.T,camera)
                self.check['nominal_sensor_accepted']=bool(self.check['passed'] and self.check['nominal_optical_model']['passed'])
            self.camera=camera;self.conversion=conversion
            write_new(self.output/'camera_projection_check.json',self.check)
        elif c.get('nominal_camera'):
            from .virtual_rgbd import projection_check
            from .nominal_camera import validate_near_optics
            cid=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
            pose=np.eye(4);pose[:3,3]=data.cam_xpos[cid];pose[:3,:3]=data.cam_xmat[cid].reshape(3,3)
            pose=pose@self.conversion.T
            self.check=projection_check(dict(np=np,mujoco=mj,model=model,contract=dict(source=dict(camera=self.camera))),data,depth,pose)
            self.check['nominal_optical_model']=validate_near_optics(c,data,pose,self.camera)
            self.check['nominal_sensor_accepted']=bool(self.check['passed'] and self.check['nominal_optical_model']['passed'])
        tick=time.perf_counter_ns()
        valid=np.isfinite(depth)&(depth>0)&(depth<2.)
        lo,hi=.10,1.50
        scaled=np.clip((np.nan_to_num(depth,nan=hi,posinf=hi)-lo)/(hi-lo),0,1)
        colored=self.cv2.applyColorMap(np.rint(scaled*255).astype(np.uint8),self.cv2.COLORMAP_TURBO)
        colored[~valid]=0
        ok,jpeg=self.cv2.imencode('.jpg',rgb[:,:,::-1],[self.cv2.IMWRITE_JPEG_QUALITY,80])
        ok2,png=self.cv2.imencode('.png',colored)
        if not ok or not ok2:raise RuntimeError('virtual RGB-D encoding failed')
        payload=dict(frame_index=self.frame_index,sequence=sequence,cycle=cycle,
            run_id=c['manifest']['run_id'],model_sha256=c['manifest']['model_sha256'],
            simulation_time_sec=float(data.time),camera='unknown_rgbd',width=653,height=489,
            rgb_data_url='data:image/jpeg;base64,'+base64.b64encode(jpeg).decode(),
            depth_data_url='data:image/png;base64,'+base64.b64encode(png).decode(),
            depth_scale=dict(min_m=lo,max_m=hi,colormap='TURBO',normalization='fixed',invalid_color='black'),
            depth_center_m=float(depth[244,326]) if valid[244,326] else None,
            depth_valid_fraction=float(np.mean(valid)),renderer=self.renderer_name,
            sensor_accepted_for_algorithm=False,scope='actual virtual-camera diagnostic; optical model unaccepted')
        if self.carton_scene_option is not None:
            optical_camera_id=model.camera('unknown_rgbd').id
            optical_rotation=data.cam_xmat[optical_camera_id].reshape(3,3)@np.diag([1.,-1.,-1.])
            ok_rgb,lossless_rgb=self.cv2.imencode('.png',rgb[:,:,::-1])
            if not ok_rgb:raise RuntimeError('carton raw RGB encoding failed')
            payload.update(physical_step=source_step,capture_monotonic_ns=source_monotonic_ns,
                render_complete_monotonic_ns=render_complete_monotonic_ns,
                wall_clock='time.monotonic_ns in native physics worker',
                camera_intrinsics=dict(self.camera,depth_unit='m'),
                camera_pose=dict(position_m=data.cam_xpos[optical_camera_id].tolist(),
                    R_world_from_optical=optical_rotation.tolist(),optical_axes='x right y down z forward'))
        self.encoding_ns+=time.perf_counter_ns()-tick
        if self.check.get('nominal_sensor_accepted'):
            payload.update(sensor_accepted_for_algorithm=True,
                scope='ideal CAD-nominal virtual RGB-D; not real hand-eye calibration',
                nominal_optics=True,hardware_calibration_accepted=False)
            if c.get('measured_camera'):
                payload.update(scope='recorded measured camera mount; ideal optics; no new hardware calibration',
                    measured_mount=True,mount_source=c['measured_camera']['calibration'])
        tick=time.perf_counter_ns();prefix=self.directory/('%06d'%self.frame_index)
        prefix.with_suffix('.jpg').write_bytes(jpeg.tobytes())
        prefix.with_suffix('.png').write_bytes(png.tobytes())
        if self.remote_renderer is not None and getattr(self.remote_renderer,'root',None) is not None:
            from .depth_record import retain
            retained=retain(prefix,depth,self.remote_renderer.root)
            self.depth_reference_frames+=1
            self.depth_npy_duplicate_bytes_avoided+=retained['original_npy_bytes']
        else:
            np.save(prefix.with_suffix('.depth.npy'),depth,allow_pickle=False)
        if self.carton_scene_option is not None:
            rgb_path=prefix.with_suffix('.rgb.png')
            with rgb_path.open('xb') as f:f.write(lossless_rgb.tobytes())
            payload.update(rgb_lossless_path=rgb_path.relative_to(self.output).as_posix(),
                depth_axial_m_path=prefix.with_suffix('.depth.npy').relative_to(self.output).as_posix(),
                raw_saved_monotonic_ns=time.monotonic_ns())
        with (self.directory/'frames.jsonl').open('a') as f:
            import json
            f.write(json.dumps({k:v for k,v in payload.items() if not k.endswith('_data_url')},allow_nan=False)+'\n')
        self.disk_ns+=time.perf_counter_ns()-tick
        self.frame_index+=1
        # Samples are real renders after real steps. Preserve the rate grid
        # instead of accumulating timestep quantization or display throttling.
        self.next_time=(math.floor(float(data.time)*self.sample_hz+1e-9)+1)/self.sample_hz
        self.last_cycle=cycle;self.latest=payload
        self.packet=None
        if self.check.get('nominal_sensor_accepted'):
            cid=mj.mj_name2id(model,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')
            pose=np.eye(4);pose[:3,3]=data.cam_xpos[cid];pose[:3,:3]=data.cam_xmat[cid].reshape(3,3)
            pose=pose@self.conversion.T
            palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
            tool=np.eye(4);tool[:3,:3]=data.xmat[palm].reshape(3,3)
            tool[:3,3]=data.xpos[palm]+tool[:3,:3]@np.array([-.0002,-.0003,.13118])
            # Existing captured SDK depth unit. It is not depth accuracy.
            scale=9.999999747378752e-05
            raw=np.where(valid,np.rint(depth/scale),0).clip(0,65535).astype(np.uint16)
            self.packet=(dict(color_bgr=np.ascontiguousarray(rgb[:,:,::-1]),depth_raw=raw,
                joint_positions=np.array([data.qpos[model.jnt_qposadr[j]] for j in c['joints'][:6]]),
                T_base_camera_link=pose,T_tool_camera_link=np.linalg.inv(tool)@pose),
                dict(schema=1,run_id=c['manifest']['run_id'],sequence=sequence,
                     stamp_ns=self.epoch_ns+round(float(data.time)*1e9),simulation_time_sec=float(data.time),
                     frame_id='camera_link',camera=dict(self.camera,depth_scale=scale),
                     joint_names=['Joint%d'%i for i in range(1,7)],
                     time_source='actual_mujoco_time_with_declared_session_epoch'))
        archive_proof=None
        if self.stream:
            archive_proof=self.stream.append(self.packet,simulation_time=float(data.time),cycle=cycle,
                               frame_index=self.frame_index-1)
        if self.fault:
            self.packet=self.fault.apply(self.packet,self.frame_index-1)
            self.derived_stream.append(self.packet,simulation_time=float(data.time),cycle=cycle,
                                       frame_index=self.frame_index-1,reuse_archive=archive_proof)
            payload.update(sensor_fault=self.fault.config,
                scope='ideal rendered display; algorithm depth has separately recorded uncalibrated stress injection')
        return payload

    def export_packet(self):
        from .evidence import write_new
        from .unknown_packet import load_packet
        if self.packet is None:return dict(exported=False,reason='nominal optical validation failed')
        arrays,meta=self.packet;meta=dict(meta);directory=self.output/'public_sensor';directory.mkdir()
        self.c['np'].savez_compressed(directory/'sensor.npz',**arrays)
        meta['arrays_sha256']=reference(directory/'sensor.npz')['sha256']
        write_new(directory/'sensor.json',meta);load_packet(directory)
        return dict(exported=True,packet=reference(directory/'sensor.json'),scope='ideal nominal simulated sensor only')

    def metrics(self):
        return dict(frames=self.frame_index,render_sec=self.render_ns/1e9,encoding_sec=self.encoding_ns/1e9,
                    remote_render=self.remote_renderer.metrics() if self.remote_renderer else None,
                    sensor_stream=self.stream.metrics() if self.stream else None,
                    sensor_fault=self.fault.metrics() if self.fault else None,
                    derived_sensor_stream=self.derived_stream.metrics() if self.derived_stream else None,
                    raw_image_io_sec=self.disk_ns/1e9,requested_simulation_hz=self.sample_hz,renderer=self.renderer_name,
                    depth_reference_frames=self.depth_reference_frames,
                    depth_npy_duplicate_bytes_avoided=self.depth_npy_duplicate_bytes_avoided,
                    optics_accepted=bool(self.check and self.check.get('nominal_sensor_accepted')),
                    optics_scope=('recorded measured mount; ideal optics; no new hardware calibration'
                        if self.c.get('measured_camera') else 'ideal CAD nominal only'
                        if self.c.get('nominal_camera') else 'unaccepted recorded hand-eye'),
                    hardware_calibration_accepted=False,images_passed_to_algorithm=False,projection_check=self.check)

    def close(self):
        if self.remote_renderer:self.remote_renderer.close()
        if self.renderer:self.renderer.close()
