"""One original-client network qualification using an unchanged historical sensor frame."""
import argparse
import os
from pathlib import Path
import time

from .evidence import reference, write_new
from .gpu_channel import CudaChannel
from .gpu_wire import loads
from .unknown_packet import load_packet


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session',type=Path,required=True);p.add_argument('--sensor',type=Path,required=True)
    p.add_argument('--scene-manifest',type=Path,required=True);p.add_argument('--wait-sec',type=float,default=600.)
    args=p.parse_args()
    if not 0<=args.wait_sec<=1500:raise ValueError('finite worker wait required')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    from alicia_flexible_grasp.vision.remote_grasp6d_client import RemoteGrasp6DClient
    meta,arrays=load_packet(args.sensor)
    scene=loads(args.scene_manifest.read_bytes())
    if scene['run_id']!=meta['run_id']:raise ValueError('source scene/run differs')
    source=reference(args.sensor/'sensor.json')
    channel=CudaChannel(args.session,out,meta['run_id'],scene['model_sha256'])
    result=dict(schema=1,kind='historical_RGBD_live_CUDA_transport_qualification',sensor=source,
        scene_manifest=reference(args.scene_manifest),source_stamp_ns=meta['stamp_ns'],source_sequence=meta['sequence'],
        source_simulation_time_sec=meta['simulation_time_sec'],historical_input=True,
        physical_steps=0,complete_task_trials=0,success=None,lift_tested=False)
    try:
        deadline=time.monotonic()+args.wait_sec
        last_error=None
        while True:
            try:channel.health();break
            except (OSError,ValueError,RuntimeError) as exc:
                last_error=str(exc)
                if time.monotonic()>=deadline:raise TimeoutError('CUDA worker never became ready: '+last_error)
                time.sleep(.25)
        # No network call uses this deliberately unreachable URL; only bytes transport is replaced.
        client=RemoteGrasp6DClient('http://127.0.0.1:1',timeout_sec=60.,require_candidate_depth=True)
        client._request_bytes=lambda path,data:channel.request_bytes(client,path,data)
        health=client.health();write_new(out/'actual_backend_health.json',health)
        intrinsics=type('CameraCalibration',(),meta['camera'])()
        began=time.monotonic()
        bundle=client.predict_bundle(arrays['color_bgr'],arrays['depth_raw'],intrinsics,request_id=1,
            snapshot_stamp_sec=meta['stamp_ns']/1e9,stamp_sec=meta['stamp_ns']/1e9,frame_id=meta['frame_id'],
            max_candidates=12,max_gripper_width_m=.05,candidate_width_tolerance_m=0.)
        from .evidence import plain
        result.update(status='ORIGINAL_CLIENT_REAL_CUDA_ROUNDTRIP_PASSED',candidate_count=len(bundle.candidates),
            encode_ms=bundle.encode_ms,transport_ms=bundle.transport_ms,decode_ms=bundle.decode_ms,
            performance=plain(dict(bundle.performance)),diagnostics=plain(dict(bundle.diagnostics)),
            wall_sec=time.monotonic()-began,stamp_preserved=bundle.snapshot_stamp_sec==meta['stamp_ns']/1e9,
            original_protocol_validator_used=True)
    except Exception as exc:
        result.update(status='BLOCKED_OR_FAILED',error=type(exc).__name__+': '+str(exc))
    finally:
        channel.close();write_new(out/'results.json',result)
        (out/'analysis_summary.md').write_text(
            '# CUDA transport qualification\n\n'+str(result['status'])+'\n\n'+
            'Historical RGB-D, zero physical steps and zero complete-task trials. '+
            'Original request timestamps and protocol/candidate checks retained.\n\n'+
            str(result.get('error','Returned candidates: '+str(result.get('candidate_count'))))+'\n')
    print(result['status'])
    return 0 if result['status']=='ORIGINAL_CLIENT_REAL_CUDA_ROUNDTRIP_PASSED' else 1


if __name__=='__main__':raise SystemExit(main())
