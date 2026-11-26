"""Finite recorded-pixel compute profile; no rendering service or mj_step.

Every pixel and dynamic state comes from a bound completed run. The unchanged
sensor calculations are compared against its original public packets.
"""
import argparse
import base64
import cProfile
import json
import os
from pathlib import Path
import pstats
import time
from unittest.mock import patch

from .evidence import checked_path, write_new


def run(criteria):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel isolation required')
    from .a_dynamic_model import load_engine
    from .live_telemetry import CameraTelemetry
    from .render_decode_fast import validate_reply
    from .unknown_packet import load_packet
    mj,np,_=load_engine()
    def forbidden(*a,**kw):raise AssertionError('recorded profile must never step physics')
    mj.mj_step=forbidden
    cfg=json.loads(Path(criteria).read_bytes());output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    assert len(cfg['frames'])==cfg['maximum_frames']==24
    path=checked_path(cfg['scene_manifest']);manifest=json.loads(path.read_bytes())
    for ref in cfg['assets'].values():checked_path(ref)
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
    frozen=[]
    for row in cfg['frames']:
        job=json.loads(checked_path(row['request']).read_bytes())
        response=json.loads(checked_path(row['response']).read_bytes())
        consumed=json.loads(checked_path(row['consumed']).read_bytes())
        assert consumed['response_sha256']==row['response']['sha256']
        metadata,arrays=load_packet(checked_path(row['packet']).parent)
        frozen.append((job,response,consumed,metadata,arrays))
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
        camera=CameraTelemetry(context,output,sample_hz=15.,record_sensor_stream=True,
                               render_session='recorded_pixels_only')
    camera.epoch_ns=frozen[0][0]['epoch_ns']
    profile=cProfile.Profile();timing=[];checks=[]
    try:
        for job,_,_,metadata,arrays in frozen:
            state=np.frombuffer(base64.b64decode(job['state_b64']),dtype='<f8').copy()
            mj.mj_setState(model,data,state,manifest['state_spec'])
            tick=time.perf_counter_ns();cpu=time.thread_time_ns()
            profile.enable()
            result=camera.update(data,job['cycle'],job['sequence'],force=True)
            profile.disable()
            timing.append(dict(source_frame_index=job['frame_index'],wall_sec=(time.perf_counter_ns()-tick)/1e9,
                               cpu_sec=(time.thread_time_ns()-cpu)/1e9))
            assert result['sensor_accepted_for_algorithm']
            restored=np.empty_like(state);mj.mj_getState(model,data,restored,manifest['state_spec'])
            assert restored.tobytes()==state.tobytes()
            actual,meta=camera.packet
            assert meta['stamp_ns']==metadata['stamp_ns'] and meta['simulation_time_sec']==metadata['simulation_time_sec']
            assert all(actual[k].dtype==arrays[k].dtype and actual[k].tobytes()==arrays[k].tobytes() for k in arrays)
            checks.append(dict(source_frame_index=job['frame_index'],all_arrays_and_stamps_exact=True,
                               projection=camera.check['passed'],near_optics=camera.check['nominal_optical_model']['passed']))
        profile.dump_stats(str(output/'sensor_update.prof'))
        with (output/'profile.txt').open('x') as f:pstats.Stats(profile,stream=f).sort_stats('cumulative').print_stats(45)
        write_new(output/'results.json',dict(kind='recorded_actual_state_pixel_compute_profile',
            timings=timing,checks=checks,frames=len(checks),sensor_metrics=camera.metrics(),
            accepted=len(checks)==24,physical_steps=0,new_gpu_requests=0,full_task_entries=0,
            no_runtime_code_modified=True,hardware_connected=False))
    finally:camera.close()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--criteria',required=True)
    run(p.parse_args().criteria)
