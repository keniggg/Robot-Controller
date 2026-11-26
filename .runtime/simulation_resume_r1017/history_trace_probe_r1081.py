"""One finite, zero-step replay of R1071 render requests 0..39.

The root owner must supply a new 300-second historical session and invoke this
file through run_isolated. This file starts no service, performs no networking
and renders nothing on Ubuntu. Only session_id and transport monotonic times
may differ in derived requests. The original state, run, scene and source
timestamps remain unchanged. No failed session or frame is retried.
"""
import argparse
import base64
import os
from pathlib import Path
import time
import traceback

from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_wire import loads, sha
from simulation_validation.render_channel import RemoteRenderer, load_session
from simulation_validation.render_history import context
from simulation_validation.render_state import restore_render_state
from simulation_validation.render_wire_v2 import (
    identity, scene_key, scene_manifest, unpack_scene, validate_request,
)


CAMPAIGN = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
                'simulation_supplement_completion_20261109T041430Z')
SOURCE_ROOT = CAMPAIGN/'link_r1069/experiments/gpu_render_task_r1071/physics/render_channel'
ORIGINAL_SESSION = CAMPAIGN/'render_task_r1070/session.json'
PLAN = CAMPAIGN/'render_phase_trace_plan_r1080/criteria.json'
COUNT = 40
MUTABLE_FIELDS = frozenset(('session_id', 'created_monotonic_ns', 'deadline_monotonic_ns'))
SOURCE_FIELDS = ('run_id', 'model_sha256', 'scene_sha256', 'state_sha256',
                 'state_b64', 'state_size', 'state_spec', 'frame_index',
                 'sequence', 'cycle', 'epoch_ns', 'stamp_ns', 'simulation_time_sec')


def validate_source_request(job, number, binding, epoch_ns):
    state = validate_request(job, dict(session_id=binding['session_id'], max_frames=COUNT))
    if (job['frame_index'] != number or job['run_id'] != binding['run_id']
            or job['scene_sha256'] != binding['scene_sha256']
            or job['epoch_ns'] != epoch_ns
            or any(job[k] != binding['manifest'][k]
                   for k in ('model_sha256', 'state_size', 'state_spec'))):
        raise ValueError('original frame order, source clock or scene identity differs')
    budget = (120 if number == 0 else 2)*10**9
    if job['deadline_monotonic_ns']-job['created_monotonic_ns'] != budget:
        raise ValueError('exact original first/warm request budgets required')
    return state


def unchanged_request(original, emitted, new_session_id):
    """Compare all wire keys, including schema/kind, without inspecting pixels."""
    if set(original) != set(emitted) or emitted['session_id'] != new_session_id:
        return False
    if (type(emitted['created_monotonic_ns']) is not int
            or type(emitted['deadline_monotonic_ns']) is not int
            or emitted['created_monotonic_ns'] <= 0
            or emitted['deadline_monotonic_ns']-emitted['created_monotonic_ns']
            != original['deadline_monotonic_ns']-original['created_monotonic_ns']):
        return False
    return all(emitted[k] == value for k, value in original.items() if k not in MUTABLE_FIELDS)


def originals(source_root=SOURCE_ROOT, original_session_path=ORIGINAL_SESSION):
    """Read and validate historical bytes only; no MuJoCo import or file write."""
    source_root = Path(source_root).resolve(strict=True)
    original_session_path = Path(original_session_path).resolve(strict=True)
    original_session = load_session(original_session_path)
    binding_path = source_root/'binding.json'; binding_raw = binding_path.read_bytes()
    binding = loads(binding_raw)
    if (binding['session_id'] != original_session['session_id']
            or source_root.parent != Path(original_session['physics_output'])
            or scene_key(binding['manifest']) != binding['scene_sha256']):
        raise ValueError('original session/scene binding differs')
    archive_path = source_root/'scene.zip'; archive = archive_path.read_bytes()
    if len(archive) != binding['archive_bytes'] or sha(archive) != binding['archive_sha256']:
        raise ValueError('original scene archive differs')
    config_path = source_root.parent/'sensor_process/configuration.json'
    config = loads(config_path.read_bytes()); manifest = config['manifest']
    if (scene_manifest(manifest) != binding['manifest']
            or manifest['run_id'] != binding['run_id']
            or config['spec'] != binding['manifest']['state_spec']):
        raise ValueError('original sensor context/scene identity differs')
    frames = []
    for number in range(COUNT):
        path = source_root/('%06d'%number)/'request.json'
        raw = path.read_bytes(); job = loads(raw)
        state = validate_source_request(job, number, binding, config['epoch_ns'])
        frames.append(dict(path=path, raw=raw, job=job, state=state))
    return dict(root=source_root, session_path=original_session_path,
                session=original_session, binding_path=binding_path,
                binding_raw=binding_raw, binding=binding,
                archive_path=archive_path, archive=archive, config_path=config_path,
                manifest=manifest, epoch_ns=config['epoch_ns'], frames=frames)


def frame_evidence(root, frame, new_session_id):
    number = frame['job']['frame_index']; path = root/('%06d'%number)
    emitted_path = path/'request.json'
    emitted = loads(emitted_path.read_bytes()) if emitted_path.exists() else None
    artifacts = {name: reference(path/name) for name in
                 ('request.json', 'lease.json', 'response.json', 'failure.json',
                  'cancelled.json', 'consumed.json') if (path/name).exists()}
    return dict(frame_index=number, original_request=reference(frame['path']),
                original_state_sha256=frame['job']['state_sha256'],
                original_stamp_ns=frame['job']['stamp_ns'],
                original_epoch_ns=frame['job']['epoch_ns'], artifacts=artifacts,
                emitted_source_fields_unchanged=(
                    unchanged_request(frame['job'], emitted, new_session_id)
                    if emitted is not None else None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('run_isolated is required; no unsandboxed or service fallback')
    output = args.output.resolve(strict=True)
    if output != Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True):
        raise ValueError('output must be the sole verified isolated output')
    session = load_session(args.session)
    if (Path(session['physics_output']) != output
            or session['purpose'] != 'historical_optical_qualification'
            or session['max_frames'] != COUNT or session['lifetime_sec'] != 300
            or session.get('automatic_retry') is not False):
        raise ValueError('one new 300-second, forty-frame historical-only session required')
    plan = loads(PLAN.read_bytes())
    if (plan['max_frames'] != COUNT or plan['lifetime_sec'] != 300
            or plan['historical_states']['original_frames'] != list(range(COUNT))
            or plan['maximum_history_sessions'] != 1 or plan['maximum_full_tasks'] != 0):
        raise ValueError('frozen forty-frame diagnostic plan required')
    if checked_path(plan['original_frame39_request']) != SOURCE_ROOT/'000039/request.json':
        raise ValueError('frozen last original input differs')
    old = originals()
    if (session['session_id'] == old['session']['session_id']
            or session['worker_files'] != old['session']['worker_files']):
        raise ValueError('fresh session with byte-identical reviewed Windows sources required')
    copies = output/'original_requests'; copies.mkdir()
    for frame in old['frames']:
        with (copies/('%06d.json'%frame['job']['frame_index'])).open('xb') as stream:
            stream.write(frame['raw'])
    for name, raw in (('source_binding.json', old['binding_raw']),
                      ('source_scene.zip', old['archive'])):
        with (output/name).open('xb') as stream: stream.write(raw)
    scene = unpack_scene(old['archive'], old['binding']['manifest'], output/'historical_scene')
    write_new(scene/'manifest.json', old['manifest'])
    c = context(dict(manifest=reference(scene/'manifest.json')))
    mj, np = c['mj'], c['np']; attempts = []
    def forbidden(*_, **__):
        attempts.append(dict(at_monotonic_ns=time.monotonic_ns()))
        raise RuntimeError('forty-frame historical probe forbids all physical stepping')
    for name in ('mj_step', 'mj_step1', 'mj_step2'):
        setattr(mj, name, forbidden)
    data = mj.MjData(c['model'])
    write_new(output/'probe_inputs.json', dict(
        kind='forty_historical_state_transport_phase_diagnostic', plan=reference(PLAN),
        source_root=str(SOURCE_ROOT), source_session=reference(ORIGINAL_SESSION),
        source_binding=reference(old['binding_path']), source_archive=reference(old['archive_path']),
        original_sensor_configuration=reference(old['config_path']),
        session=reference(args.session), context_manifest=reference(scene/'manifest.json'),
        inputs=[dict(frame_index=f['job']['frame_index'], original=reference(f['path']),
                     preserved=reference(copies/('%06d.json'%f['job']['frame_index'])),
                     state_sha256=f['job']['state_sha256'], original_identity=identity(f['job']))
                for f in old['frames']],
        permitted_derived_request_changes=sorted(MUTABLE_FIELDS),
        archive_container_repacking_declared=True, model_and_asset_bytes_changed=False,
        source_requests_modified=False, physical_steps=0, complete_task_trials=0))

    renderer = None; primary_failure = None; close_failure = None
    frames = 0; began = time.monotonic(); checks = []; repacked = None
    try:
        renderer = RemoteRenderer(c, output, args.session, old['epoch_ns'])
        binding = loads((renderer.root/'binding.json').read_bytes())
        if any(binding[k] != old['binding'][k] for k in ('run_id','scene_sha256','manifest')):
            raise ValueError('ordinary renderer changed historical scene identity')
        repacked = dict(original_sha256=old['binding']['archive_sha256'],
                        new_sha256=binding['archive_sha256'], container_bytes_may_differ=True,
                        all_model_and_asset_sha256_identical=True)
        for frame in old['frames']:
            source = frame['job']; state = frame['state']
            restoration = restore_render_state(mj, c['model'], data, state, c['spec'])
            expected = base64.b64decode(source['state_b64'], validate=True)
            actual = np.empty_like(state); mj.mj_getState(c['model'], data, actual, c['spec'])
            if actual.tobytes() != expected:
                raise ValueError('historical state did not restore byte exactly')
            renderer.capture(data, source['cycle'], source['sequence'], source['frame_index'])
            evidence = frame_evidence(renderer.root, frame, session['session_id'])
            if evidence['emitted_source_fields_unchanged'] is not True:
                raise ValueError('derived request changed original source identity')
            receipt = loads((renderer.root/('%06d'%source['frame_index'])/'consumed.json').read_bytes())
            actual = np.empty_like(state); mj.mj_getState(c['model'], data, actual, c['spec'])
            if actual.tobytes() != expected or attempts:
                raise ValueError('render replica state changed or physics was attempted')
            checks.append(dict(**evidence, restoration=restoration,
                               fully_validated_consumer_ack=receipt))
            frames += 1
    except BaseException as exc:
        primary_failure = dict(type=type(exc).__name__, message=str(exc),
                               traceback=traceback.format_exc())
    finally:
        if renderer is not None:
            try: renderer.close()
            except BaseException as exc:
                close_failure = dict(type=type(exc).__name__, message=str(exc),
                                     traceback=traceback.format_exc())
        root = output/'render_channel'
        evidence = [frame_evidence(root, frame, session['session_id']) for frame in old['frames']]
        emitted = [item for item in evidence if 'request.json' in item['artifacts']]
        unchanged = bool(emitted) and all(
            item['emitted_source_fields_unchanged'] is True for item in emitted)
        inputs_unchanged = all(reference(f['path'])['sha256'] == sha(f['raw']) for f in old['frames'])
        passed = (frames == COUNT and len(checks) == COUNT and len(emitted) == COUNT
                  and unchanged and inputs_unchanged and not attempts
                  and primary_failure is None and close_failure is None)
        write_new(output/'history_trace_probe_results.json', dict(
            kind='forty_historical_state_transport_phase_diagnostic', historical_input=True,
            transport_probe_passed=passed, frames=frames, expected_frames=COUNT,
            failure=primary_failure, close_failure=close_failure,
            source_fields_unchanged=unchanged, original_requests_unchanged=inputs_unchanged,
            original_state_sha256=[f['job']['state_sha256'] for f in old['frames']],
            original_epoch_ns=old['epoch_ns'], checks=checks, all_frame_artifacts=evidence,
            original_capture_deadline_sec=120, original_warm_deadline_sec=2,
            archive_repacking=repacked, wall_sec=time.monotonic()-began,
            physical_steps=0, blocked_step_attempts=len(attempts), complete_task_trials=0,
            new_physical_task_started=False, lift_tested=False,
            cpu_renderer_fallback=False, ubuntu_opengl_calls=0,
            optical_qualification=False, realtime_accepted=False, complete_task_accepted=False,
            metrics=renderer.metrics() if renderer else None,
            note='Transport diagnostic only. Review broker trace completeness and Windows receipt separately.'))
    if not passed:
        raise RuntimeError('forty-frame historical transport diagnostic did not pass; no retry')


if __name__ == '__main__':
    main()
