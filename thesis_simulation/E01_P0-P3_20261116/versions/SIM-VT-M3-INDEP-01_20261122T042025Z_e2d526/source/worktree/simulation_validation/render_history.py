"""Finite historical-state GPU optical qualification; never a new physical/task run."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

from .evidence import checked_path, reference, write_new
from .gpu_wire import loads
from .render_state import restore_render_state
from .render_qualification import POLICY
from .depth_record import reference_for_depth, load_depth


def prepare(source, output, count=120):
    """Freeze distinct original capture times spanning the already-closed run."""
    source = Path(source).resolve(strict=True); output = Path(output)
    if count != 120: raise ValueError('this finite comparison freezes exactly 120 historical captures')
    rows = [json.loads(line) for line in (source/'public_sensor_stream/frames.jsonl').read_text().splitlines()]
    usable = [row for row in rows if row['packet'] and row['simulation_time_sec'] > 0]
    if len(usable) < count: raise ValueError('insufficient distinct evidenced historical frames')
    indices = [round(i*(len(usable)-1)/(count-1)) for i in range(count)]
    selected = [usable[i] for i in indices]
    wanted = {row['simulation_time_sec']: row for row in selected}; states = {}
    trace = source/'round_00/trajectory.jsonl'
    with trace.open() as f:
        for line in f:
            row = json.loads(line)
            if row['simulation_time_sec'] in wanted: states[row['simulation_time_sec']] = row
    if set(states) != set(wanted): raise ValueError('a captured frame lacks its exact actual physical state')
    captures = []
    for item in selected:
        meta = loads(checked_path(item['packet']).read_bytes()); state = states[item['simulation_time_sec']]
        if state['run_id'] != meta['run_id'] or state['state'][0] != meta['simulation_time_sec']:
            raise ValueError('historical image/state time or run differs')
        captures.append(dict(original_frame_index=item['frame_index'], sequence=meta['sequence'],
            cycle=item['cycle'], simulation_time_sec=meta['simulation_time_sec'], stamp_ns=meta['stamp_ns'],
            epoch_ns=meta['stamp_ns']-round(meta['simulation_time_sec']*1e9), state=state['state'],
            original_sensor=item['packet'], original_depth=reference_for_depth(source/'rgbd'/('%06d.depth.npy'%item['frame_index']))))
    if len({row['epoch_ns'] for row in captures}) != 1: raise ValueError('mixed historical epochs')
    value = dict(schema=1, kind='historical_state_gpu_render_qualification', captures=captures,
        manifest=reference(source/'scene/manifest.json'), trace=reference(trace),
        original_stream=reference(source/'public_sensor_stream/frames.jsonl'),
        selected_count=count, original_capture_hz=15, selection='120 evenly indexed distinct original captures across closed run',
        criteria=dict(all_original_optical_checks=True, source_bytes_and_stamps_unchanged=True,
            windows_physical_steps=0, ubuntu_physical_steps=0, warm_roundtrip_p95_max_sec=1/15),
        complete_task_trials=0, new_physics_steps=0)
    write_new(output, value)
    return value


def context(inputs):
    if os.environ.get('INTEGRATED_SANDBOX') != '1': raise RuntimeError('kernel-isolated read-only replay required')
    os.environ['MUJOCO_GL'] = 'disable'
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'.runtime/mujoco-3.2.3'))
    import mujoco as mj
    import numpy as np
    if mj.__version__ != '3.2.3': raise ValueError('original MuJoCo version required')
    def forbidden(*_, **__): raise RuntimeError('historical optical qualification cannot step physics')
    for name in ('mj_step', 'mj_step1', 'mj_step2'): setattr(mj, name, forbidden)
    manifest_path = checked_path(inputs['manifest']); manifest = loads(manifest_path.read_bytes())
    for name, checksum in manifest['files'].items():
        if reference(manifest_path.parent/name)['sha256'] != checksum: raise ValueError('historical scene changed')
    nominal = loads(checked_path(manifest['nominal_camera_audit']).read_bytes())
    measured = loads(checked_path(manifest['measured_camera_audit']).read_bytes())
    delta = np.asarray(measured['applied_camera_rigid_transform'])
    nominal = dict(nominal,
        rotation_A_from_vendor_mesh=(delta[:3,:3]@np.asarray(nominal['rotation_A_from_vendor_mesh'])).tolist(),
        translation_A_from_vendor_mesh_m=(delta[:3,:3]@np.asarray(nominal['translation_A_from_vendor_mesh_m'])+delta[:3,3]).tolist())
    model = mj.MjModel.from_xml_path(str(manifest_path.parent/'model.xml'))
    return dict(mj=mj, np=np, model=model, manifest=manifest, scene=manifest_path.parent,
        spec=manifest['state_spec'], nominal_camera=nominal, measured_camera=measured,
        joints=[mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, 'Joint%d'%i) for i in range(1,7)])


def main():
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('--inputs', type=Path, required=True)
    p.add_argument('--render-session', type=Path); p.add_argument('--preflight-only', action='store_true')
    args = p.parse_args()
    if bool(args.render_session) == bool(args.preflight_only): raise ValueError('choose remote render or read-only state preflight')
    inputs = loads(args.inputs.read_bytes())
    capture_source=inputs.get('capture_source','recorded_rgbd')
    if capture_source=='actual_physics_states':
        from .render_physics_history import validate_inputs
        validate_inputs(inputs)
    elif capture_source!='recorded_rgbd':raise ValueError('unknown historical capture source')
    c = context(inputs); mj, np = c['mj'], c['np']
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']); data = mj.MjData(c['model'])
    checked_path(inputs['trace'])
    if capture_source=='recorded_rgbd':checked_path(inputs['original_stream'])
    camera = None; checks = []; began = time.monotonic()
    if args.render_session:
        from .live_telemetry import CameraTelemetry
        camera = CameraTelemetry(c, output, sample_hz=15, render_session=args.render_session)
        camera.epoch_ns = inputs['captures'][0]['epoch_ns']; camera.remote_renderer.epoch_ns = camera.epoch_ns
    try:
        for number, row in enumerate(inputs['captures']):
            if capture_source=='recorded_rgbd':
                checked_path(row['original_sensor']); depth_path=checked_path(row['original_depth'])
                if depth_path.name.endswith('.depth.ref.json'):load_depth(depth_path)
            state = np.asarray(row['state'], dtype=float)
            restoration = restore_render_state(mj, c['model'], data, state, c['spec'])
            after = np.empty_like(state); mj.mj_getState(c['model'], data, after, c['spec'])
            if state.tobytes() != after.tobytes(): raise ValueError('historical render replica changed recorded state')
            if camera:
                camera.update(data, row['cycle'], row['sequence'], force=True)
                if camera.packet is None or camera.packet[1]['stamp_ns'] != row['stamp_ns']:
                    raise ValueError('original optical acceptance or integer source stamp failed')
                checks.append(dict(number=number, original_frame_index=row['original_frame_index'],
                    original_stamp_ns=row['stamp_ns'], passed=camera.check['nominal_sensor_accepted'],
                    p95_ray_error_m=camera.check['p95_error_m']))
            else: checks.append(dict(number=number, restoration=restoration, source_stamp_ns=row['stamp_ns']))
        result = dict(kind=inputs['kind'], input_reference=reference(args.inputs), frames=len(checks), checks=checks,
            capture_source=capture_source,prior_images_available=capture_source=='recorded_rgbd',
            ubuntu_physical_steps=0, complete_task_trials=0, all_state_bytes_unchanged=True,
            windows_gpu_tested=bool(camera), preflight_only=args.preflight_only, wall_sec=time.monotonic()-began)
        if camera:
            receipts = [loads(line) for line in (camera.remote_renderer.root/'events.jsonl').read_bytes().splitlines()]
            warm = [r['roundtrip_sec'] for r in receipts[1:]]
            sensor_passed=len(checks)==120 and all(x['passed'] for x in checks)
            realtime_passed=bool(np.percentile(warm,95)<=1/15)
            result.update(metrics=camera.metrics(), model_sha256=c['manifest']['model_sha256'],
                scene_sha256=camera.remote_renderer.scene_sha256,
                worker_registration=reference(args.render_session.parent/'broker/worker_registration.json'),
                first_capture_roundtrip_sec=receipts[0]['roundtrip_sec'], warm_roundtrip_p95_sec=float(np.percentile(warm,95)),
                accepted=sensor_passed and realtime_passed,
                qualification_policy=POLICY,sensor_contract_passed=sensor_passed,
                all_source_stamps_unchanged=True,realtime_15hz_target_passed=realtime_passed,
                realtime_target_sec=1/15,realtime_target_is_task_gate=False,
                realtime_target_basis='1/15 simulated-second capture period, interpreted as a realtime wall-throughput goal; not an original robot gate')
        else: result.update(accepted_for_gpu_or_task=False)
        if camera:
            camera.close()  # Flush recorded data before an accepted result can exist.
            result['spool_durability'] = camera.remote_renderer.durability
            result['wall_sec'] = time.monotonic()-began
        write_new(output/'history_results.json', result)
    finally:
        if camera: camera.close()


if __name__ == '__main__': main()
