"""Independent R1657 history receiver with Ubuntu-only publication timing."""
import argparse
import base64
import inspect
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
from textwrap import dedent
import time
import uuid

from simulation_validation import render_broker
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import ROOT, launch, unit_info
from simulation_validation.isolation import WORKSPACE, _storage, run_isolated
from simulation_validation import render_spool
from simulation_validation.render_wire_v2 import identity, validate_renderer


HOST = '192.168.26.129'
PORT = 8771
LIFETIME = 1800
REPLAY_WATCHDOG = 240
COUNT = 120
SOURCE_HASH = 'fbac8efa3720e72bac416aabe4a2299cb35c0f3118694b043d819d676b8198a8'
INPUT_HASH = 'f2067b610129e4e64d507ec12d64f88aa5cdc72e97568dbbb3b5671af46c2bfe'
BROKER_HASH = '8b20fc18a93641208e5f04fbd6893d9ce32acaf458d1223378ce8ac147fcdd3e'
SPOOL_HASH = 'ba5dcba726d5c2aa589c25c503e1a2113d9b4922c1ec17d7fa16ac5e0682f449'
CHANNEL_HASH = 'b5b2388de088fd3e775fc702f49cbb615d92074121959b65069ce63a6834ed22'
REVIEW_KIT_HASH = '764cabefdc37172dcda986a6486718f86a7228ccec3ad48944ea4cb3d3c610bc'
ACCESS = ROOT / 'access/access.json'
CAMPAIGN = ROOT.parent / 'simulation_supplement_completion_20261109T041430Z'
UNIT = 'simulation-render-history-r1671.service'
PUBLISH_POINTS = (
    'json_serialize_begin_ns', 'json_serialize_end_ns', 'temp_write_begin_ns',
    'temp_write_return_ns', 'temp_close_complete_ns', 'replace_begin_ns', 'replace_return_ns',
    'temp_flush_begin_ns', 'temp_flush_return_ns', 'temp_fsync_begin_ns', 'temp_fsync_return_ns',
)
CONSUMER_POINTS = ('capture_begin_ns', 'consumer_read_begin_ns', 'consumer_read_return_ns',
                   'consumer_validate_complete_ns')
FRAME_KEY = ('session_id', 'frame_index', 'sequence', 'stamp_ns')


def read(path):
    return json.loads(path.read_bytes())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def control():
    require(read(CAMPAIGN / 'checkpoint/PAUSED.json')['user_paused'] is False,
            'user pause is active')


def response_publisher(original, samples):
    """Time the original transient publish sequence only for the RGB-D response."""
    def publish(path, reply):
        path = Path(path)
        if path.name != 'response.json':
            return original(path, reply)
        points = dict.fromkeys(PUBLISH_POINTS)
        samples.append(dict(identity(reply), pixels_sha256=reply['pixels_sha256'], points=points))
        temporary = path.with_name('.'+path.name+'.'+uuid.uuid4().hex)
        try:
            with temporary.open('xb') as stream:
                points['json_serialize_begin_ns'] = time.monotonic_ns()
                payload = render_spool.dumps(reply)
                points['json_serialize_end_ns'] = time.monotonic_ns()
                payload += b'\n'
                points['temp_write_begin_ns'] = time.monotonic_ns()
                stream.write(payload)
                points['temp_write_return_ns'] = time.monotonic_ns()
                del payload
            points['temp_close_complete_ns'] = time.monotonic_ns()
            points['replace_begin_ns'] = time.monotonic_ns()
            temporary.replace(path)
            points['replace_return_ns'] = time.monotonic_ns()
        finally:
            if temporary.exists():
                temporary.unlink()

    return publish


def timing_clock():
    try:
        return dict(name='CLOCK_MONOTONIC', unit='ns',
                    boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                    time_namespace=os.readlink('/proc/self/ns/time'))
    except OSError:
        return None


def save_samples(path, samples):
    """Defer diag I/O until the measured stream or last result ACK has ended."""
    try:
        if not path.exists():
            render_spool.publish(path, dict(schema=1, clock=timing_clock(), frames=samples))
    except OSError:
        # A missing diagnostic file never changes a renderer ACK or result.
        pass


def install_consumer_timing(samples):
    from simulation_validation import render_channel

    checked_path(dict(path=render_channel.__file__, sha256=CHANNEL_HASH))
    capture = inspect.getsource(render_channel.RemoteRenderer.capture)
    read_call = "                    response_raw = (path/'response.json').read_bytes()\n"
    receipt_written = "                    self.count += 1\n"
    require(capture.count(read_call) == capture.count(receipt_written) == 1,
            'frozen consumer timing sites differ')
    capture = capture.replace(read_call,
        "                    response_path = path/'response.json'\n"
        '                    response_read_begin_ns = time.monotonic_ns()\n'
        '                    response_raw = response_path.read_bytes()\n'
        '                    response_read_return_ns = time.monotonic_ns()\n')
    capture = capture.replace(receipt_written,
        '                    record_response_read(job, reply, began, response_read_begin_ns,\n'
        '                                         response_read_return_ns, received)\n' + receipt_written)

    def record_response_read(job, reply, began, read_start, read_return, received):
        samples.append(dict(identity(job), pixels_sha256=reply['pixels_sha256'], points=dict(
            capture_begin_ns=began, consumer_read_begin_ns=read_start, consumer_read_return_ns=read_return,
            consumer_validate_complete_ns=received)))

    # Compile the SHA-bound function in this private child only. Keep module
    # globals shared so its original dependencies and runtime guards still apply.
    render_channel.record_response_read = record_response_read
    namespace = {}
    exec(compile(dedent(capture), str(Path(__file__).resolve()), 'exec'), vars(render_channel), namespace)
    render_channel.RemoteRenderer.capture = namespace['capture']


def history(out):
    from simulation_validation import render_history

    session_path = out / 'session.json'
    session = read(session_path)
    checked_path(session['receiver'])
    inputs = checked_path(session['historical_inputs'])
    samples = []
    install_consumer_timing(samples)
    original_argv = sys.argv
    try:
        sys.argv = [original_argv[0], '--inputs', str(inputs), '--render-session', str(session_path)]
        render_history.main()
    finally:
        sys.argv = original_argv
        save_samples(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'response_read_timing.json', samples)


def timing_index(report):
    frames = {}
    for row in report['frames']:
        key = tuple(row[k] for k in FRAME_KEY)
        require(key not in frames, 'duplicate diagnostic frame identity')
        frames[key] = row
    return frames


def join_response_timings(broker, consumer):
    """Pair by source identity and preserve signed same-host overlap evidence."""
    before, after = timing_index(broker), timing_index(consumer)
    same_clock = bool(broker['clock'] and broker['clock'] == consumer['clock'])
    frames = []
    for key in sorted(before.keys() | after.keys()):
        publication, reception = before.get(key), after.get(key)
        row = dict(publication if publication is not None else reception)
        row.pop('points')
        if publication is not None and reception is not None:
            require(all(reception[k] == row[k] for k in row), 'diagnostic source or pixel identity differs')
        row.update(dict.fromkeys(PUBLISH_POINTS + CONSUMER_POINTS))
        for observation in (publication, reception):
            if observation is not None:
                row.update(observation['points'])
        replace_return, read_begin = row['replace_return_ns'], row['consumer_read_begin_ns']
        gap = read_begin - replace_return if same_clock and None not in (replace_return, read_begin) else None
        read_return = row['consumer_read_return_ns']
        row['consumer_read_duration_ns'] = read_return - read_begin if None not in (read_return, read_begin) else None
        row['replace_return_to_consumer_read_ns'] = gap
        row['consumer_read_started_before_replace_return'] = None if gap is None else gap < 0
        frames.append(row)
    return dict(schema=1, broker_clock=broker['clock'], consumer_clock=consumer['clock'],
                same_clock=same_clock, matched_frames=len(before.keys() & after.keys()), frames=frames)


def collect_response_timings(out, physics, replay_passed):
    unavailable = dict(clock=None, frames=[])
    response_paths = (out/'broker/response_publish_timing.json', physics/'response_read_timing.json')
    report_path = out/'response_timing.json'
    try:
        if replay_passed:
            # This wait is after the isolated consumer has finished. Allow the
            # already-sent last ACK's handler to drain its diagnostic buffer.
            deadline = time.monotonic() + 2
            while not response_paths[0].is_file() and time.monotonic() < deadline:
                time.sleep(.02)
        result = join_response_timings(*(read(path) if path.is_file() else unavailable for path in response_paths))
        result['missing_reports'] = [p.name for p in response_paths if not p.is_file()]
        render_spool.publish(report_path, result)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
        # Keep diagnostic failure independent from the original result check.
        try:
            render_spool.publish(report_path, dict(schema=1, diagnostic_error=str(exc)))
        except OSError:
            pass


def verify_states(inputs, previous):
    captures = read(inputs)['captures']
    require(len(captures) == COUNT, 'historical input count differs')
    previous_channel = previous / 'experiments/history/physics/render_channel'
    binding = read(previous_channel / 'binding.json')
    scene = reference(previous_channel / 'scene.zip')
    require(scene['sha256'] == binding['archive_sha256'], 'sealed scene archive differs')
    old_rows = (previous_channel / 'events.jsonl').read_bytes().splitlines()
    require(len(old_rows) == COUNT, 'R1657 receipt count differs')
    for index, (capture, row) in enumerate(zip(captures, old_rows)):
        receipt = json.loads(row)
        job = read(previous_channel / f'{index:06d}/request.json')
        state = struct.pack(f"<{len(capture['state'])}d", *capture['state'])
        require(state == base64.b64decode(job['state_b64'], validate=True)
                and render_broker.sha(state) == job['state_sha256'] == receipt['state_sha256']
                and job['frame_index'] == receipt['frame_index'] == index
                and all(capture[k] == job[k] == receipt[k] for k in
                        ('stamp_ns', 'epoch_ns', 'cycle', 'sequence', 'simulation_time_sec')),
                f'R1657 historical state or source stamp differs at {index}')
    return scene


def serve(out):
    """Use the independent relay with a local response-publish timer."""
    source = checked_path(dict(path=render_broker.__file__, sha256=BROKER_HASH))
    checked_path(dict(path=render_spool.__file__, sha256=SPOOL_HASH))
    samples = []
    timing_path = out/'broker/response_publish_timing.json'
    render_broker.publish = response_publisher(render_broker.publish, samples)
    original = inspect.getsource(render_broker.serve)
    require(original.count('8770') == 3, 'reviewed broker port sites differ')
    exec(compile(original.replace('8770', str(PORT)), str(source) + ':history-port', 'exec'),
         vars(render_broker))
    discovery = render_broker.discovery_session
    create_handler = render_broker.handler_type
    launcher = checked_path(read(out / 'session.json')['history_launcher']).read_bytes()

    def describe(session):
        return dict(discovery(session), input_manifest_sha256=INPUT_HASH,
                    history_launcher_sha256=render_broker.sha(launcher), codec='r5_level1')

    def handler(*args):
        base = create_handler(*args)
        store, _, access, _, _, stop, _ = args

        class HistoryHandler(base):
            def handle_one_request(self):
                super().handle_one_request()
                if getattr(self, 'path', None) == '/result' and store.index == session['max_frames']:
                    save_samples(timing_path, samples)

            def do_GET(self):
                if self.path != '/windows-one-shot.py':
                    return super().do_GET()
                if stop.is_set() or time.monotonic() >= store.deadline:
                    self.reply(dict(error='activation closed'), 400, close=True)
                elif render_broker.authorized(self.client_address[0],
                                              self.headers.get('Authorization'), access):
                    self.reply(launcher, close=True)
                else:
                    self.reply(dict(error='authenticated Windows renderer required'), 401, close=True)

        return HistoryHandler

    render_broker.discovery_session = describe
    render_broker.handler_type = handler
    try:
        render_broker.serve(argparse.Namespace(session=out / 'session.json', access=ACCESS,
            bundle=CAMPAIGN / 'windows_render_package_r1232/kit', output=out / 'broker',
            listen=HOST, http_phase_trace=True))
    finally:
        save_samples(timing_path, samples)


def interrupted(*_):
    raise InterruptedError('owned history service stopped')


def supervise(out):
    session = read(out / 'session.json')
    checked_path(session['receiver'])
    inputs = checked_path(session['historical_inputs'])
    manifest = checked_path(session['source_manifest'])
    physics = Path(session['physics_output'])
    broker = out / 'broker'
    storage, _ = _storage(broker, 'ssd')
    storage.validate(out, expected=session['storage_binding'])
    control()
    broker.mkdir()
    (broker / 'empty').mkdir()
    command = ['/usr/bin/bwrap', '--die-with-parent', '--new-session', '--unshare-user',
        '--unshare-pid', '--unshare-ipc', '--unshare-uts', '--cap-drop', 'ALL', '--ro-bind', '/', '/',
        '--dev', '/dev', '--proc', '/proc', '--tmpfs', '/tmp', '--tmpfs', '/var/tmp',
        '--ro-bind', str(broker / 'empty'), '/run', '--ro-bind', str(broker / 'empty'), '/sys',
        '--bind', str(broker), str(broker), '--bind', str(physics.parent.parent), str(physics.parent.parent),
        '--chdir', str(WORKSPACE), '/usr/bin/python3', '-B', '-s', __file__, 'serve', str(out)]
    env = dict(PATH='/usr/bin:/bin', LANG='C.UTF-8', PYTHONPATH=str(WORKSPACE), PYTHONNOUSERSITE='1',
        SIMULATION_RENDER_BROKER='1', RENDER_HOST_MNT=os.readlink('/proc/self/ns/mnt'))
    write_new(broker / 'command.json', dict(argv=command))
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupted)
    began = time.monotonic()
    failure = None
    history = None
    with (broker / 'stdout.log').open('x') as log:
        child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            reg_path = broker / 'worker_registration.json'
            deadline = began + LIFETIME - REPLAY_WATCHDOG - 15
            while time.monotonic() < deadline:
                require(child.poll() is None, 'owned render broker exited before registration')
                control()
                storage.validate(out, expected=session['storage_binding'])
                status_path = broker / 'worker_status.json'
                status = read(status_path) if status_path.exists() else {}
                if (status.get('status') == 'ready' and status.get('session_id') == session['session_id']
                        and 0 <= time.monotonic_ns() - status['received_monotonic_ns'] < 6_000_000_000):
                    break
                time.sleep(.5)
            else:
                raise TimeoutError('no fresh registration before the bounded wait expired')
            reg = read(reg_path)
            require(reg['files'] == session['worker_files'], 'registered worker source differs')
            validate_renderer(reg['renderer'])
            write_new(out / 'actual_worker.json', dict(registration=reference(reg_path), status=status))
            result = run_isolated(physics, manifest, [__file__, 'history', str(out)],
                cpus=[4, 5, 6, 7], timeout_sec=REPLAY_WATCHDOG)
            write_new(out / 'isolation_receipt.json', result)
            collect_response_timings(out, physics, result['passed'])
            require(result['passed'], 'zero-step historical renderer failed')
            history = read(physics / 'history_results.json')
            require(history['frames'] == COUNT and history['ubuntu_physical_steps'] == 0
                    and history['all_state_bytes_unchanged'] and history['all_source_stamps_unchanged']
                    and history['sensor_contract_passed'], 'historic identity/optical checks failed')
            require(reference(physics / 'render_channel/scene.zip')['sha256']
                    == session['original_scene_archive']['sha256'], 'replayed scene archive differs')
        except Exception as exc:
            failure = dict(type=type(exc).__name__, message=str(exc))
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.SIG_IGN)
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
    storage.validate(out, expected=session['storage_binding'])
    write_new(out / 'results.json', dict(session_id=session['session_id'], failure=failure,
        history=reference(physics / 'history_results.json') if history is not None else None,
        measurement_complete=failure is None, physical_steps=0, complete_task_trials=0,
        broker_returncode=child.returncode, wall_sec=time.monotonic() - began))
    return int(failure is not None)


def start(out):
    control()
    require(not subprocess.check_output(['ss', '-H', '-ltn', f'sport = :{PORT}']).strip(),
            'dedicated port is already in use')
    require({4, 5, 6, 7} <= os.sched_getaffinity(0), 'historical producer CPU allocation unavailable')
    free_kib = next(int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()
                    if line.startswith('MemAvailable:'))
    require(free_kib >= 4 * 1024**2, 'insufficient memory for the historical contrast')
    checked_path(dict(path=render_broker.__file__, sha256=BROKER_HASH))
    render_broker.load_access(ACCESS)
    previous = CAMPAIGN / 'realtime_history_r1657'
    original = read(previous / 'session.json')
    inputs = checked_path(dict(path=str(CAMPAIGN / 'render_states_r874/historical_inputs.json'), sha256=INPUT_HASH))
    manifest = checked_path(dict(path=str(CAMPAIGN / 'source_manifest_r1646.json'), sha256=SOURCE_HASH))
    for path, checksum in read(manifest)['canonical_source_sha256'].items():
        checked_path(dict(path=path, sha256=checksum))
    archive = verify_states(inputs, previous)
    kit = CAMPAIGN / 'windows_render_package_r1232/kit'
    checked_path(dict(path=str(kit / 'render-kit.zip'), sha256=REVIEW_KIT_HASH))
    review = read(checked_path(original['windows_local_review_receipt']))
    require(review['reviewed'] and review['files'] == original['worker_files'] == read(kit / 'render-kit.json')['files']
            and review['bundle_sha256'] == REVIEW_KIT_HASH, 'R5 local review binding differs')
    launcher = Path(__file__).with_name('windows_one_shot.py').read_bytes()
    storage, binding = _storage(out, 'ssd')
    out.mkdir(mode=0o700)
    storage.validate(out, expected=binding)
    physics = out / 'experiments/history/physics'
    physics.parent.mkdir(parents=True)
    helper = out / 'receiver.py'
    helper.write_bytes(Path(__file__).read_bytes())
    (out / 'windows_one_shot.py').write_bytes(launcher)
    isolated_manifest = read(manifest)
    isolated_manifest['canonical_source_sha256'][str(helper)] = reference(helper)['sha256']
    isolated_manifest['response_timing_base_manifest'] = reference(manifest)
    timed_manifest_path = out / 'source_manifest_with_response_timing.json'
    write_new(timed_manifest_path, isolated_manifest)
    session = dict(original, session_id='render-' + uuid.uuid4().hex, lifetime_sec=LIFETIME,
        storage_binding=binding, physics_output=str(physics), source_manifest=reference(timed_manifest_path),
        historical_inputs=reference(inputs))
    session.pop('realtime_measurement_plan')
    session.update(original_scene_archive=archive, history_launcher=reference(out / 'windows_one_shot.py'),
        receiver=reference(helper), port=PORT, codec='r5_level1', maximum_registration_wait_sec=LIFETIME-REPLAY_WATCHDOG-15,
        replay_watchdog_sec=REPLAY_WATCHDOG, automatic_retry=False, physical_steps=0,
        realtime_target_sec=1/15, memory_available_kib=free_kib, cpu_affinity=sorted(os.sched_getaffinity(0)))
    write_new(out / 'session.json', session)
    write_new(out / 'startup_receipt.json', launch(UNIT,
        ['/usr/bin/env', 'PYTHONPATH='+str(WORKSPACE), '/usr/bin/python3', '-B', '-s',
         str(helper), 'supervise', str(out)], LIFETIME+15))
    ready_path = out / 'broker/ready.json'
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if ready_path.is_file():
            ready = read(ready_path)
            unit = unit_info(UNIT)
            require(ready['session_id'] == session['session_id'] and ready['port'] == PORT
                    and unit.get('ActiveState') == 'active' and unit.get('MainPID') not in (None, '0')
                    and f'{HOST}:{PORT}' in subprocess.check_output(['ss', '-H', '-ltn', f'sport = :{PORT}'], text=True),
                    'live listener/activation binding differs')
            print(json.dumps(dict(endpoint=f'https://{HOST}:{PORT}', session_id=session['session_id'],
                input_manifest_sha256=INPUT_HASH, launcher_sha256=session['history_launcher']['sha256'],
                ready=ready, main_pid=unit['MainPID'], output=str(out)), ensure_ascii=False), flush=True)
            return
        time.sleep(.1)
    raise TimeoutError('no authenticated history listener ready; see owned broker log and journal')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('start', 'supervise', 'serve', 'history'))
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    raise SystemExit(globals()[args.operation](args.output))
