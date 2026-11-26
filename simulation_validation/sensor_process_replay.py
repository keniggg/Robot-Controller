"""Finite separate-process replay of bound historical pixels; never live CUDA.

This diagnostic supplies its renderer explicitly to the private child entry.
The runtime entry has no fixture selection or remote executable interface.
"""
import argparse
import base64
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

from .evidence import checked_path, write_new


def inputs(criteria):
    from .unknown_packet import load_packet
    cfg=json.loads(Path(criteria).read_bytes())
    assert len(cfg['frames'])==cfg['maximum_frames']==24
    path=checked_path(cfg['scene_manifest']);manifest=json.loads(path.read_bytes())
    for ref in cfg['assets'].values():checked_path(ref)
    frozen=[]
    for row in cfg['frames']:
        job=json.loads(checked_path(row['request']).read_bytes())
        response=json.loads(checked_path(row['response']).read_bytes())
        consumed=json.loads(checked_path(row['consumed']).read_bytes())
        assert consumed['response_sha256']==row['response']['sha256']
        metadata,arrays=load_packet(checked_path(row['packet']).parent)
        frozen.append((job,response,consumed,metadata,arrays))
    return cfg,path,manifest,frozen


def child(configuration, criteria):
    from .sensor_process import child_main
    from .render_decode_fast import validate_reply
    from .live_telemetry import CameraTelemetry
    _,_,manifest,frozen=inputs(criteria)
    def camera_factory(context, *args, **kwargs):
        mj,np,model=context['mj'],context['np'],context['model']
        class RecordedRenderer:
            def __init__(self,*a):
                self.count=0;self.renderer_name='recorded actual GPU pixels; no live renderer'
            def capture(self,data,cycle,sequence,frame_index,**kw):
                assert frame_index==self.count
                job,response,consumed,_,_=frozen[self.count]
                value=np.empty(manifest['state_size']);mj.mj_getState(model,data,value,manifest['state_spec'])
                assert value.tobytes()==base64.b64decode(job['state_b64'])
                assert (cycle,sequence)==(job['cycle'],job['sequence'])
                rgb,depth=validate_reply(response,job,consumed['worker_id'])
                self.count+=1;return rgb,depth
            def metrics(self):return dict(recorded_frames=self.count,new_gpu_requests=0,physical_steps=0)
            def close(self):pass
        with patch('simulation_validation.render_channel.RemoteRenderer',RecordedRenderer):
            return CameraTelemetry(context,*args,**kwargs)
    return child_main(configuration,camera_factory=camera_factory)


def run(criteria):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    from .a_dynamic_model import load_engine
    from .sensor_process import SensorProcess,block_steps
    from .pipelined_rgbd import PipelinedCamera
    cfg,path,manifest,frozen=inputs(criteria)
    mj,np,_=load_engine();blocked=block_steps(mj)
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    model=mj.MjModel.from_xml_path(str(path.parent/'model.xml'));data=mj.MjData(model)
    nominal=json.loads(checked_path(cfg['nominal']).read_bytes())
    measured=json.loads(checked_path(cfg['measured']).read_bytes())
    delta=np.array(measured['applied_camera_rigid_transform'])
    nominal=dict(nominal,
        rotation_A_from_vendor_mesh=(delta[:3,:3]@np.array(nominal['rotation_A_from_vendor_mesh'])).tolist(),
        translation_A_from_vendor_mesh_m=(delta[:3,:3]@np.array(nominal['translation_A_from_vendor_mesh_m'])+delta[:3,3]).tolist())
    context=dict(mj=mj,np=np,model=model,spec=manifest['state_spec'],manifest=manifest,
        scene=path.parent,nominal_camera=nominal,measured_camera=measured,
        joints=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n)
                for n in ['Joint%d'%i for i in range(1,7)]+['left_finger','right_finger']])
    class RecordedProcess(SensorProcess):
        def _load_render_session(self,path):
            return {}  # Explicit recorded-pixel backend uses unchanged default capture budget.
        def _settings(self,settings):
            self.epoch_ns=frozen[0][0]['epoch_ns']
            return dict(settings,epoch_ns=self.epoch_ns)
        def _command(self,configuration):
            return [sys.executable,'-B','-s','-m','simulation_validation.sensor_process_replay','--child-config',str(configuration),
                    '--criteria',str(criteria)]
    backend=RecordedProcess(context,output,sample_hz=15.,record_sensor_stream=True,
                            render_session='recorded_pixels_only')
    camera=PipelinedCamera(backend);checks=[];began=time.monotonic_ns()
    try:
        for i,(job,_,_,metadata,arrays) in enumerate(frozen):
            state=np.frombuffer(base64.b64decode(job['state_b64']),dtype='<f8').copy()
            mj.mj_setState(model,data,state,manifest['state_spec'])
            camera.update(data,job['cycle'],job['sequence'],force=True)
            # Subsequent owner writes cannot alter the already captured state.
            data.qpos[:]=0
            if i==23:camera.close()  # Drain the last real outstanding exposure.
            else:camera.metrics()
            actual,meta=camera.packet
            assert camera.latest['sensor_accepted_for_algorithm']
            assert meta['stamp_ns']==metadata['stamp_ns'] and meta['simulation_time_sec']==metadata['simulation_time_sec']
            assert set(actual)==set(arrays)
            assert all(actual[k].dtype==arrays[k].dtype and actual[k].tobytes()==arrays[k].tobytes() for k in arrays)
            checks.append(dict(source_frame_index=job['frame_index'],all_arrays_and_stamps_exact=True))
        child_result=json.loads((output/'sensor_process/child_results.json').read_bytes())
        parent_result=json.loads((output/'sensor_process/parent_results.json').read_bytes())
        assert child_result['frames']==24 and not child_result['failure']
        assert child_result['physical_steps']==child_result['blocked_step_attempts']==0
        assert parent_result['returncode']==0 and not parent_result['shutdown_error']
        assert backend.process.poll()==0 and blocked[0]==0
        write_new(output/'results.json',dict(kind='recorded_actual_state_pixel_separate_process_replay',
            checks=checks,frames=len(checks),wall_sec=(time.monotonic_ns()-began)/1e9,
            sensor_metrics=camera.metrics(),accepted=True,physical_steps=0,new_gpu_requests=0,
            full_task_entries=0,child_closed=True,final_pending_drained=True,hardware_connected=False))
    finally:camera.close()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--criteria',required=True)
    p.add_argument('--child-config');args=p.parse_args()
    if args.child_config:raise SystemExit(child(args.child_config,args.criteria))
    run(args.criteria)
