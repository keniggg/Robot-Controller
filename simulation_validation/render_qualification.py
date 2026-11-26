"""Sensor integrity admission for isolated simulation, separate from realtime speed goals."""
from .evidence import checked_path
from .gpu_wire import loads
from .render_wire_v2 import finite, scene_key, validate_renderer


POLICY='sensor_integrity_with_separate_realtime_benchmark_v1'


def require_sensor_qualified(session,manifest):
    if session['purpose']=='historical_optical_qualification':return
    q=loads(checked_path(session['qualification']).read_bytes())
    registration=loads(checked_path(q['worker_registration']).read_bytes())
    validate_renderer(registration['renderer'])
    if (q.get('kind')!='historical_state_gpu_render_qualification'
            or q.get('qualification_policy')!=POLICY or q.get('sensor_contract_passed') is not True
            or q.get('windows_gpu_tested') is not True or q.get('frames')!=120
            or q.get('ubuntu_physical_steps')!=0 or q.get('all_state_bytes_unchanged') is not True
            or q.get('all_source_stamps_unchanged') is not True
            or q.get('scene_sha256')!=scene_key(manifest) or q.get('model_sha256')!=manifest['model_sha256']
            or registration['files']!=session['worker_files']):
        raise ValueError('same-scene actual Windows sensor-integrity qualification required')
    inputs=loads(checked_path(q['input_reference']).read_bytes());checks=q.get('checks',[])
    captures=inputs.get('captures',[])
    if len(checks)!=120 or len(captures)!=120:
        raise ValueError('exactly 120 evidenced historical source/optical checks required')
    for i,(row,original) in enumerate(zip(checks,captures)):
        if (row.get('number')!=i or row.get('passed') is not True
                or row.get('original_frame_index')!=original['original_frame_index']
                or row.get('original_stamp_ns')!=original['stamp_ns']):
            raise ValueError('historical optical check or original integer stamp differs')
    # Existing warmed transport deadline remains two wall seconds, checked for
    # every live frame. The 1/15s throughput goal is reported, not a new robot gate.
    finite(q.get('warm_roundtrip_p95_sec'),0,2.)
    if not isinstance(q.get('realtime_15hz_target_passed'),bool):
        raise ValueError('separate realtime performance outcome must be explicit')
