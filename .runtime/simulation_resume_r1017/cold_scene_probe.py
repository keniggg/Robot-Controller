"""One frozen historical first-frame render through the unchanged transport.

Preparation only until the root agent supplies a NEW session/output and runs
this file through run_isolated. No broker/service/CUDA is started here.

The original request, binding and scene ZIP are preserved. A new communication
request retains the exact original physical state/run/source clock fields;
only its session and current bounded transport clocks are new. The ordinary
RemoteRenderer constructor may repack the ZIP container, and both archive
hashes are recorded. Model/asset bytes must remain identical.
"""
import argparse
import base64
import json
import os
from pathlib import Path
import time
import traceback

from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_wire import loads, sha
from simulation_validation.render_channel import RemoteRenderer, load_session
from simulation_validation.render_history import context
from simulation_validation.render_state import restore_render_state
from simulation_validation.render_wire_v2 import (
    identity, scene_key, scene_manifest, unpack_scene, validate_request,
)


CAMPAIGN = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
                'simulation_supplement_completion_20261109T041430Z')
DEFAULT_REQUEST = CAMPAIGN/'link_r1023/experiments/gpu_render_task_r1025/physics/render_channel/000000/request.json'
SOURCE_FIELDS = ('run_id', 'model_sha256', 'scene_sha256', 'state_sha256',
                 'state_b64', 'state_size', 'state_spec', 'frame_index',
                 'sequence', 'cycle', 'epoch_ns', 'stamp_ns', 'simulation_time_sec')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True,
                   help='same fresh physics path used by run_isolated and session.physics_output')
    p.add_argument('--source-request', type=Path, default=DEFAULT_REQUEST)
    args = p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('run_isolated is required; no unsandboxed or service fallback')
    output = args.output.resolve(strict=True)
    if output != Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True):
        raise ValueError('output must be the sole verified isolated output')
    session = load_session(args.session)
    if (Path(session['physics_output']) != output
            or session['purpose'] != 'historical_optical_qualification'
            or session['max_frames'] != 1):
        raise ValueError('new explicit one-frame historical-only render session required')

    source_path = args.source_request.resolve(strict=True)
    source_root = source_path.parent.parent
    physical_root = source_root.parent
    if source_path.parent.name != '000000' or source_root.name != 'render_channel':
        raise ValueError('only an evidenced original first-frame request is accepted')
    source_raw = source_path.read_bytes()
    source = loads(source_raw)
    state = validate_request(source, dict(session_id=source['session_id'], max_frames=1))
    if source['frame_index'] != 0 or source['sequence'] != 0:
        raise ValueError('this probe freezes the original first request only')
    if session['session_id'] == source['session_id']:
        raise ValueError('failed original session cannot be reused')
    original_binding_path = source_root/'binding.json'
    original_binding_raw = original_binding_path.read_bytes()
    original_binding = loads(original_binding_raw)
    if (original_binding['session_id'] != source['session_id']
            or original_binding['run_id'] != source['run_id']
            or original_binding['scene_sha256'] != source['scene_sha256']
            or scene_key(original_binding['manifest']) != source['scene_sha256']
            or any(original_binding['manifest'][k] != source[k]
                   for k in ('model_sha256', 'state_size', 'state_spec'))):
        raise ValueError('frozen first state and scene binding differ')
    archive_path = source_root/'scene.zip'
    archive = archive_path.read_bytes()
    if (len(archive) != original_binding['archive_bytes']
            or sha(archive) != original_binding['archive_sha256']):
        raise ValueError('original scene archive differs')

    with (output/'source_request.json').open('xb') as f: f.write(source_raw)
    with (output/'source_binding.json').open('xb') as f: f.write(original_binding_raw)
    with (output/'source_scene.zip').open('xb') as f: f.write(archive)
    scene = unpack_scene(archive, original_binding['manifest'], output/'historical_scene')
    # R1025 failed before writing scene/manifest.json, but its sealed sensor
    # process configuration contains the complete original context manifest.
    # Recover that mapping unchanged; its public subset must match the wire.
    sensor_config_path = physical_root/'sensor_process/configuration.json'
    sensor_config = loads(sensor_config_path.read_bytes())
    original_manifest = sensor_config['manifest']
    if (scene_manifest(original_manifest) != original_binding['manifest']
            or original_manifest['run_id'] != source['run_id']
            or sensor_config['epoch_ns'] != source['epoch_ns']
            or sensor_config['spec'] != source['state_spec']):
        raise ValueError('original sensor context does not bind the frozen first state')
    write_new(scene/'manifest.json', original_manifest)
    c = context(dict(manifest=reference(scene/'manifest.json')))
    mj, np = c['mj'], c['np']
    attempts = []
    def forbidden(*_, **__):
        attempts.append(dict(at_monotonic_ns=time.monotonic_ns()))
        raise RuntimeError('historical first-frame probe forbids all physical stepping')
    for name in ('mj_step', 'mj_step1', 'mj_step2'):
        setattr(mj, name, forbidden)
    data = mj.MjData(c['model'])
    restoration = restore_render_state(mj, c['model'], data, state, c['spec'])
    expected = base64.b64decode(source['state_b64'], validate=True)
    actual = np.empty_like(state); mj.mj_getState(c['model'], data, actual, c['spec'])
    if actual.tobytes() != expected:
        raise ValueError('historical state did not restore byte exactly')
    write_new(output/'probe_inputs.json', dict(
        kind='one_historical_first_state_cold_scene_transport_probe',
        source_request=reference(source_path), source_binding=reference(original_binding_path),
        source_archive=reference(archive_path), preserved_archive=reference(output/'source_scene.zip'),
        original_sensor_configuration=reference(sensor_config_path),
        context_manifest=reference(scene/'manifest.json'), session=reference(args.session),
        original_identity=identity(source), state_bytes_preserved=True,
        source_epoch_and_stamp_preserved=True, original_request_file_edited=False,
        permitted_derived_request_changes=['session_id', 'created_monotonic_ns', 'deadline_monotonic_ns'],
        archive_container_repacking_declared=True, model_and_asset_bytes_changed=False,
        physical_steps=0, complete_task_trials=0, optical_qualification=False))

    renderer = None; failure = None; frames = 0; began = time.monotonic()
    receipt = None; emitted = None; repacked = None
    try:
        # Reuse the original constructor/capture/status/validation/ACK path.
        renderer = RemoteRenderer(c, output, args.session, source['epoch_ns'])
        new_binding = loads((renderer.root/'binding.json').read_bytes())
        if (new_binding['run_id'] != original_binding['run_id']
                or new_binding['scene_sha256'] != original_binding['scene_sha256']
                or new_binding['manifest'] != original_binding['manifest']):
            raise ValueError('ordinary renderer changed original scene identity')
        repacked = dict(original_sha256=original_binding['archive_sha256'],
                        new_sha256=new_binding['archive_sha256'],
                        container_bytes_may_differ=True, all_asset_sha256_identical=True)
        renderer.capture(data, source['cycle'], source['sequence'], 0)
        emitted_path = renderer.root/'000000/request.json'
        emitted = loads(emitted_path.read_bytes())
        if any(emitted[k] != source[k] for k in SOURCE_FIELDS):
            raise ValueError('derived request changed historical state/source identity')
        receipt = loads((renderer.root/'000000/consumed.json').read_bytes())
        actual = np.empty_like(state); mj.mj_getState(c['model'], data, actual, c['spec'])
        if actual.tobytes() != expected or attempts:
            raise ValueError('historical renderer state changed or physics was attempted')
        frames = 1
    except BaseException as exc:
        failure = dict(type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc())
        raise
    finally:
        if renderer is not None:
            try: renderer.close()
            except BaseException as exc:
                if failure is None:
                    failure = dict(type=type(exc).__name__, message=str(exc), phase='close')
        request_path = output/'render_channel/000000/request.json'
        if request_path.exists():
            emitted = loads(request_path.read_bytes())
            unchanged = all(emitted[k] == source[k] for k in SOURCE_FIELDS)
        else: unchanged = None
        write_new(output/'cold_scene_probe_results.json', dict(
            kind='one_historical_first_state_cold_scene_transport_probe',
            historical_input=True, frames=frames, failure=failure,
            source_fields_unchanged=unchanged, original_source_stamp_ns=source['stamp_ns'],
            source_epoch_ns=source['epoch_ns'], source_state_sha256=source['state_sha256'],
            physical_steps=0, blocked_step_attempts=len(attempts), complete_task_trials=0,
            new_physical_task_started=False, lift_tested=False,
            cpu_renderer_fallback=False, optical_qualification=False,
            realtime_accepted=False, complete_task_accepted=False,
            restoration=restoration, archive_repacking=repacked,
            original_capture_deadline_sec=120, wall_sec=time.monotonic()-began,
            metrics=renderer.metrics() if renderer else None,
            fully_validated_consumer_ack=receipt,
            note='Broker render_delivered/Windows receipt must be reviewed separately; one frame is not 120-frame optical qualification.'))
        if failure is not None and frames:
            raise RuntimeError('probe finalization failed: '+failure['message'])


if __name__ == '__main__':
    main()
