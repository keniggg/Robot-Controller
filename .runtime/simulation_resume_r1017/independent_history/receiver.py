"""One finite native-render session for the sealed R1657 historical states."""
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
import time
import uuid

from simulation_validation import render_broker
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import ROOT, launch, unit_info
from simulation_validation.isolation import WORKSPACE, _storage, run_isolated
from simulation_validation.render_wire_v2 import validate_renderer


HOST = '192.168.26.129'
PORT = 8771
LIFETIME = 1800
REPLAY_WATCHDOG = 240
COUNT = 120
SOURCE_HASH = 'fbac8efa3720e72bac416aabe4a2299cb35c0f3118694b043d819d676b8198a8'
INPUT_HASH = 'f2067b610129e4e64d507ec12d64f88aa5cdc72e97568dbbb3b5671af46c2bfe'
BROKER_HASH = '8b20fc18a93641208e5f04fbd6893d9ce32acaf458d1223378ce8ac147fcdd3e'
REVIEW_KIT_HASH = '764cabefdc37172dcda986a6486718f86a7228ccec3ad48944ea4cb3d3c610bc'
ACCESS = ROOT / 'access/access.json'
CAMPAIGN = ROOT.parent / 'simulation_supplement_completion_20261109T041430Z'
UNIT = 'simulation-render-history-r1671.service'


def read(path):
    return json.loads(path.read_bytes())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def control():
    require(read(CAMPAIGN / 'checkpoint/PAUSED.json')['user_paused'] is False,
            'user pause is active')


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
    """Use the reviewed relay with only a listen-port and discovery extension."""
    source = checked_path(dict(path=render_broker.__file__, sha256=BROKER_HASH))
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
    render_broker.serve(argparse.Namespace(session=out / 'session.json', access=ACCESS,
        bundle=CAMPAIGN / 'windows_render_package_r1232/kit', output=out / 'broker',
        listen=HOST, http_phase_trace=True))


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
            result = run_isolated(physics, manifest, ['-m', 'simulation_validation.render_history',
                '--inputs', str(inputs), '--render-session', str(out / 'session.json')],
                cpus=[4, 5, 6, 7], timeout_sec=REPLAY_WATCHDOG)
            write_new(out / 'isolation_receipt.json', result)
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
    session = dict(original, session_id='render-' + uuid.uuid4().hex, lifetime_sec=LIFETIME,
        storage_binding=binding, physics_output=str(physics), source_manifest=reference(manifest),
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
    parser.add_argument('operation', choices=('start', 'supervise', 'serve'))
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    raise SystemExit(globals()[args.operation](args.output))
