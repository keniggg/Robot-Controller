"""Independent history broker with a per-session Windows entry binding."""
import argparse
import base64
import inspect
from itertools import count
import json
import mmap
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import sys
from textwrap import dedent
from tempfile import TemporaryDirectory
from threading import Lock, local
import time
import uuid
from zipfile import ZipFile
from zlib import crc32

from simulation_validation import render_broker
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import ROOT, launch, unit_info
from simulation_validation.isolation import WORKSPACE, _storage, run_isolated
from simulation_validation import render_spool
from simulation_validation.render_http_trace import ROUTES, exception_type, safe_identity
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
PREPARED_RECEIVER_HASH = '73886bd02221aec4e22256bf3352760f7eeb5eaa2ae233a625ec61055405ee55'
SIGTERM_BASE_HASH = 'c7b6f2e1f998262d9ddc88c734f38af40203c9dc005947608753df5b0ddb74e9'
ACCESS = ROOT / 'access/access.json'
CAMPAIGN = ROOT.parent / 'simulation_supplement_completion_20261109T041430Z'
OFFLINE_EVIDENCE = CAMPAIGN / 'r1674_offline_sigterm_fixture' / 'results.json'
UNIT = 'simulation-render-history-entrybound.service'
ENTRY_REJECTION = 'registration_preflight_rejected.json'
REGISTRATION_WAIT = LIFETIME - REPLAY_WATCHDOG - 15
HTTP_EVENT_LIMIT = 32768
JOURNAL_TARGET = '/tmp/history-broker-journal'
JOURNAL_SECTIONS = dict(http=(0, HTTP_EVENT_LIMIT), publish=(HTTP_EVENT_LIMIT, COUNT),
                        store=(HTTP_EVENT_LIMIT+COUNT, COUNT*2), info=(HTTP_EVENT_LIMIT+COUNT*3, 2))
SLOT_BYTES = 2048
SLOT_HEADER = struct.Struct('<QII')  # sequence, committed payload length, checksum
JOURNAL_BYTES = (HTTP_EVENT_LIMIT+COUNT*3+2)*SLOT_BYTES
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


def require_sha256(value, field):
    if not isinstance(value, str) or re.fullmatch('[0-9a-f]{64}', value) is None:
        raise ValueError(f'{field} is missing or is not a lowercase SHA256')
    return value


class SharedBrokerJournal:
    """Bounded tmpfs records. The supervisor keeps a mapping after broker exit."""

    def __init__(self, path, *, create=False):
        with Path(path).open('x+b' if create else 'r+b') as f:
            if create:
                os.fchmod(f.fileno(), 0o600)
                f.truncate(JOURNAL_BYTES)
            require(os.fstat(f.fileno()).st_size == JOURNAL_BYTES, 'broker journal layout differs')
            self.mapping = mmap.mmap(f.fileno(), JOURNAL_BYTES, access=mmap.ACCESS_WRITE)
        self.sequence = dict.fromkeys(JOURNAL_SECTIONS, 0)
        self.lock = Lock()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.mapping.close()

    def append(self, section, row):
        raw = render_spool.dumps(row)
        if len(raw) > SLOT_BYTES-SLOT_HEADER.size:
            return
        first, count_slots = JOURNAL_SECTIONS[section]
        with self.lock:
            seq = self.sequence[section]+1
            self.sequence[section] = seq
            offset = (first+(seq-1)%count_slots)*SLOT_BYTES
            struct.pack_into('<I', self.mapping, offset+8, 0)
            SLOT_HEADER.pack_into(self.mapping, offset, seq, 0, crc32(raw))
            start = offset+SLOT_HEADER.size
            self.mapping[start:start+len(raw)] = raw
            # Publish the length last. A kill mid-record leaves an unverifiable slot.
            struct.pack_into('<I', self.mapping, offset+8, len(raw))

    def read_rows(self, section):
        first, count_slots = JOURNAL_SECTIONS[section]
        rows = []
        for slot in range(first, first+count_slots):
            offset = slot*SLOT_BYTES
            seq, size, checksum = SLOT_HEADER.unpack_from(self.mapping, offset)
            if not seq or not 0 < size <= SLOT_BYTES-SLOT_HEADER.size:
                continue
            start = offset+SLOT_HEADER.size
            raw = self.mapping[start:start+size]
            if crc32(raw) == checksum and SLOT_HEADER.unpack_from(self.mapping, offset) == (seq, size, checksum):
                rows.append((seq, json.loads(raw)))
        return sorted(rows, key=lambda row: row[0])


class JournalStoreEvents:
    def __init__(self, memory):
        self.memory = memory

    def write(self, line):
        self.memory.append('store', json.loads(line))

    def close(self):
        pass


def response_publisher(original, record_sample):
    """Time the original transient publish sequence only for the RGB-D response."""
    def publish(path, reply):
        path = Path(path)
        if path.name != 'response.json':
            return original(path, reply)
        points = dict.fromkeys(PUBLISH_POINTS)
        sample = dict(identity(reply), pixels_sha256=reply['pixels_sha256'], points=points)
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
            try:
                if temporary.exists():
                    temporary.unlink()
            finally:
                record_sample(sample)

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


def connection_exception(error):
    if isinstance(error, (socket.timeout, TimeoutError)):
        return 'TimeoutError'
    if type(error) in (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
        return type(error).__name__
    return exception_type(error)


class MemoryHttpTrace:
    def __init__(self, session_id, memory):
        self.session_id = session_id
        self.memory = memory
        self.event_ids = count(1)
        self.connection_ids = count(1)
        self.request_ids = count(1)
        self.connections = {}
        self.current = local()

    def record(self, phase, **fields):
        connection_id, request_id = getattr(self.current, 'key', (None, None))
        fields.setdefault('connection_id', connection_id)
        fields.setdefault('request_id', request_id)
        self.memory.append('http', dict(event_id=next(self.event_ids), session_id=self.session_id,
                                       monotonic_ns=time.monotonic_ns(), phase=phase, **fields))

    def request(self, route, current=None):
        if route not in ROUTES:
            return None
        job = current[1] if current is not None else None
        return MemoryRequestTrace(self, route, safe_identity(job))

    def socket_close(self, request, error=None):
        connection_id = self.connections.pop(id(request), None)
        if connection_id is not None:
            if error is None:
                self.record('socket_close_return', connection_id=connection_id)
            else:
                self.record('socket_close_exception', connection_id=connection_id,
                            exception_type=connection_exception(error))


class MemoryRequestTrace:
    def __init__(self, journal, route, job):
        self.journal, self.route, self.job = journal, route, job
        self.event('route_entry')

    def event(self, phase, **fields):
        self.phase = phase
        job = {k: v for k, v in self.job.items() if k != 'session_id'}
        self.journal.record(phase, route=self.route, **job, **fields)

    def next_result(self, value):
        if value is None:
            self.event('next_empty')
        elif 'job' in value:
            self.job = safe_identity(value['job'])
            self.event('next_job_claimed')
        else:
            self.event('next_finished')

    def call(self, operation, callback, **fields):
        self.event(operation+'_begin', **fields)
        try:
            result = callback()
        except BaseException as error:
            self.event(operation+'_exception', exception_type=connection_exception(error))
            raise
        if operation == 'body_read' and type(result) is bytes:
            fields['received_bytes'] = len(result)
        self.event(operation+'_end', **fields)
        return result

    def exception(self, error):
        self.event('dispatch_exception', during_phase=self.phase, exception_type=connection_exception(error))

    def finish(self):
        self.event('request_end')


def diagnostic_handler(base, journal):
    class HistoryHandler(base):
        def setup(self):
            super().setup()
            self.connection_id = next(journal.connection_ids)
            journal.connections[id(self.request)] = self.connection_id
            journal.record('connection_handler_ready', connection_id=self.connection_id)

        def handle_one_request(self):
            journal.current.key = (self.connection_id, next(journal.request_ids))
            self.raw_requestline = None
            self.next_entered = False
            try:
                super().handle_one_request()
                if self.raw_requestline == b'':
                    journal.record('request_line_eof')
            except BaseException as error:
                journal.record('request_exception', exception_type=connection_exception(error))
                raise
            finally:
                journal.current.key = (None, None)

        def log_error(self, fmt, *args):
            if fmt == 'Request timed out: %r' and args and isinstance(args[0], socket.timeout):
                journal.record('connection_timeout', route='/next' if self.next_entered else None,
                               exception_type='TimeoutError')
            return super().log_error(fmt, *args)

        def do_GET(self):
            if self.path in ('/render-kit.json', '/render-kit.zip', '/windows-one-shot.py'):
                return self.reply(dict(error='local timing installation required'), 404, close=True)
            if self.path == '/next':
                self.next_entered = True
                journal.record('next_handler_enter', route='/next')
            return super().do_GET()

        def send_response(self, code, message=None):
            self.diagnostic_status = int(code)
            return super().send_response(code, message)

        def end_headers(self):
            if not self.next_entered or self.request_version == 'HTTP/0.9':
                return super().end_headers()
            fields = dict(route='/next', status_code=self.diagnostic_status)
            journal.record('response_headers_write_begin', **fields)
            try:
                super().end_headers()
            except BaseException as error:
                journal.record('response_headers_write_exception', exception_type=connection_exception(error), **fields)
                raise
            journal.record('response_headers_write_return', **fields)

    return HistoryHandler


def save_broker_diagnostics(output, memory, session_id):
    """The supervisor exports committed records after the owned child exits."""
    errors = {}
    counts = {}
    for section, name in (('http', 'http_phase_trace.jsonl'), ('publish', 'response_publish_timing.json'),
                          ('store', 'events.jsonl')):
        try:
            rows = memory.read_rows(section)
            counts[section] = dict(retained=len(rows), prior_records_evicted=max(0, rows[-1][0]-len(rows)) if rows else 0)
            values = [row for _, row in rows]
            if section == 'publish':
                info = memory.read_rows('info')
                broker_clock = info[0][1]['clock'] if info else None
                render_spool.publish(output/name, dict(schema=1, clock=broker_clock, frames=values))
            else:
                with (output/name).open('xb' if section == 'http' else 'wb') as sink:
                    sink.writelines(render_spool.dumps(row)+b'\n' for row in values)
        except (OSError, ValueError, KeyError) as exc:
            errors[name] = connection_exception(exc)
    result = dict(schema=1, session_id=session_id, sections=counts, errors=errors)
    try:
        render_spool.publish(output/'diagnostic_drain.json', result)
    except OSError as exc:
        errors['diagnostic_drain.json'] = connection_exception(exc)
    return result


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


def collect_response_timings(out, physics):
    unavailable = dict(clock=None, frames=[])
    response_paths = (out/'broker/response_publish_timing.json', physics/'response_read_timing.json')
    report_path = out/'response_timing.json'
    try:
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


def verify_replayed_scene(physics, session):
    old = checked_path(session['original_scene_archive'])
    new = physics / 'render_channel/scene.zip'
    original = read(old.with_name('binding.json'))
    replay = read(new.with_name('binding.json'))
    require(all(replay[k] == original[k] for k in ('run_id', 'scene_sha256', 'manifest')),
            'replayed scene or model identity differs')
    new_ref = reference(new)
    require(new_ref['sha256'] == replay['archive_sha256'] and new.stat().st_size == replay['archive_bytes'],
            'replayed scene archive does not match its own binding')
    # Each ZIP has its own transport digest. ZIP timestamps vary with packing.
    with ZipFile(old) as a, ZipFile(new) as b:
        names = a.namelist()
        require(names == b.namelist() and len(names) == len(set(names)), 'replayed scene archive members differ')
        require(all(a.read(name) == b.read(name) for name in names), 'replayed scene member bytes differ')
    return dict(original_archive=reference(old), replay_archive=new_ref,
                scene_sha256=replay['scene_sha256'], identical_members=len(names))


def broker_serve_source(original):
    kit_load = """    descriptor = (args.bundle/'render-kit.json').read_bytes()
    archive = (args.bundle/'render-kit.zip').read_bytes(); kit = loads(descriptor)
    if sha(archive) != kit['bundle_sha256'] or kit['files'] != session['worker_files']:
        raise ValueError('review kit source identity differs')
"""
    accept = '        def get_request(self):\n'
    loop = '            while not stop.is_set() and time.monotonic() < store.deadline: server.handle_request()\n'
    teardown = '        try: store.close()\n        finally: trace.close()\n'
    require(original.count('8770') == 3 and all(original.count(s) == 1 for s in (kit_load, accept, loop, teardown)),
            'frozen broker sites differ')
    return (original.replace('8770', str(PORT)).replace(kit_load, '    descriptor = archive = None\n')
        .replace(accept, '''        def close_request(self, request):
            try:
                super().close_request(request)
            except OSError as error:
                trace.socket_close(request, error)
                raise
            trace.socket_close(request)
''' + accept)
        .replace(loop, '''            while not stop.is_set() and time.monotonic() < store.deadline:
                if (args.output/'stop_requested.json').exists():
                    break
                server.handle_request()
''')
        .replace(teardown, '''        stop.set()
        trace.record('broker_loop_exit')
        store.close()
'''))


def serve(out):
    with SharedBrokerJournal(JOURNAL_TARGET) as memory:
        serve_with_journal(out, memory)


class EntryBoundHistoryStore(render_broker.Store):
    def __init__(self, session, output, memory):
        self.expected_entry = require_sha256(session.get('history_launcher_sha256'), 'session history_launcher_sha256')
        super().__init__(session, output)
        self.events.close()
        self.events = JournalStoreEvents(memory)

    def register(self, report):
        with self.lock:
            if time.monotonic_ns() >= self.session['registration_deadline_monotonic_ns']:
                raise ValueError('historic renderer registration window expired')
            self.fresh()
            if not isinstance(report, dict):
                raise ValueError('renderer registration must be a JSON object')
            if self.worker or report.get('session_id') != self.session['session_id']:
                return super().register(report)
            actual = None
            try:
                actual = require_sha256(report.get('entry_sha256'), 'Windows registration entry_sha256')
                if actual != self.expected_entry:
                    raise ValueError('Windows registration entry SHA256 differs from the current session binding')
            except ValueError as error:
                self.failed = True
                render_broker.atom(self.output/ENTRY_REJECTION, dict(schema=1, session_id=self.session['session_id'],
                    expected_entry_sha256=self.expected_entry, reported_entry_sha256=actual, reason=str(error)))
                raise
            return super().register(report)


def serve_with_journal(out, memory):
    """Use the independent relay with a local response-publish timer."""
    source = checked_path(dict(path=render_broker.__file__, sha256=BROKER_HASH))
    checked_path(dict(path=render_spool.__file__, sha256=SPOOL_HASH))
    config = read(out / 'session.json')
    checked_path(config['receiver'])
    attestation = read(checked_path(config['windows_timing_attestation']))
    expected_entry = require_sha256(config.get('history_launcher_sha256'), 'session history_launcher_sha256')
    require_sha256(config['worker_files'].get('windows_render_worker.py'), 'session Windows worker SHA256')
    require(attestation['worker_files'] == config['worker_files']
            and expected_entry == attestation.get('launcher_sha256')
            and config['historical_inputs'] == attestation['historical_inputs']
            and config['historical_inputs']['sha256'] == INPUT_HASH,
            'local Windows timing attestation or source binding differs')
    memory.append('info', dict(clock=timing_clock()))
    journal = MemoryHttpTrace(config['session_id'], memory)
    render_broker.publish = response_publisher(render_broker.publish, lambda row: memory.append('publish', row))
    original = inspect.getsource(render_broker.serve)
    exec(compile(broker_serve_source(original), str(source) + ':history-timed', 'exec'),
         vars(render_broker))
    discovery = render_broker.discovery_session
    create_handler = render_broker.handler_type

    def describe(session):
        return dict(discovery(session), input_manifest_sha256=INPUT_HASH,
                    history_launcher_sha256=expected_entry, entry_sha256_required=True, codec='r5_level1')

    def handler(*args):
        return diagnostic_handler(create_handler(*args), journal)

    render_broker.discovery_session = describe
    render_broker.handler_type = handler
    render_broker.Store = lambda session, output: EntryBoundHistoryStore(session, output, memory)
    render_broker.HttpPhaseTrace = lambda output, enabled: journal
    render_broker.serve(argparse.Namespace(session=out / 'session.json', access=ACCESS,
        output=out / 'broker', listen=HOST, http_phase_trace=True))


def interrupted(*_):
    raise InterruptedError('owned history service stopped')


def stop_broker(child, broker, session_id, *, orderly):
    fallback = None
    signal_sent = None
    if child.poll() is None and orderly:
        try:
            write_new(broker/'stop_requested.json', dict(session_id=session_id, requested_monotonic_ns=time.monotonic_ns()))
            child.wait(timeout=8)
        except (OSError, subprocess.TimeoutExpired) as error:
            fallback = type(error).__name__
    if child.poll() is None:
        child.terminate()
        signal_sent = int(signal.SIGTERM)
        try:
            child.wait(timeout=6)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    return dict(returncode=child.returncode, signal_sent=signal_sent, orderly=orderly, fallback=fallback)


def finish_broker(child, broker, session_id, memory, failure):
    shutdown = stop_broker(child, broker, session_id, orderly=failure is None)
    try:
        diagnostics = save_broker_diagnostics(broker, memory, session_id)
    except Exception as error:
        diagnostics = dict(errors={'broker_diagnostics': connection_exception(error)})
    return dict(failure=failure, broker_returncode=shutdown['returncode'], broker_shutdown=shutdown,
                diagnostic_export=diagnostics)


def supervise(out):
    with TemporaryDirectory(dir='/dev/shm', prefix='history-broker-') as directory:
        journal_path = Path(directory)/'committed-records'
        with SharedBrokerJournal(journal_path, create=True) as memory:
            return supervise_with_journal(out, journal_path, memory)


def supervise_with_journal(out, journal_path, memory):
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
        '--bind', str(journal_path), JOURNAL_TARGET,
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
            while True:
                require(child.poll() is None, 'owned render broker exited before registration')
                control()
                storage.validate(out, expected=session['storage_binding'])
                rejected = broker/ENTRY_REJECTION
                if rejected.is_file():
                    reason = read(rejected)
                    require(reason['session_id'] == session['session_id'], 'registration rejection session differs')
                    raise RuntimeError(reason['reason'])
                status_path = broker / 'worker_status.json'
                status = read(status_path) if status_path.exists() else {}
                if (status.get('status') == 'ready' and status.get('session_id') == session['session_id']
                        and 0 <= time.monotonic_ns() - status['received_monotonic_ns'] < 6_000_000_000):
                    break
                if time.monotonic_ns() >= session['registration_deadline_monotonic_ns']:
                    raise TimeoutError('no fresh registration before the bounded wait expired')
                time.sleep(.5)
            reg = read(reg_path)
            require(reg['files'] == session['worker_files'], 'registered worker source differs')
            validate_renderer(reg['renderer'])
            write_new(out / 'actual_worker.json', dict(registration=reference(reg_path), status=status))
            result = run_isolated(physics, manifest, [__file__, 'history', str(out)],
                cpus=[4, 5, 6, 7], timeout_sec=REPLAY_WATCHDOG)
            write_new(out / 'isolation_receipt.json', result)
            require(result['passed'], 'zero-step historical renderer failed')
            history = read(physics / 'history_results.json')
            require(history['frames'] == COUNT and history['ubuntu_physical_steps'] == 0
                    and history['all_state_bytes_unchanged'] and history['all_source_stamps_unchanged']
                    and history['sensor_contract_passed'], 'historic identity/optical checks failed')
            write_new(out / 'scene_replay_comparison.json', verify_replayed_scene(physics, session))
        except Exception as exc:
            failure = dict(type=type(exc).__name__, message=str(exc))
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.SIG_IGN)
            termination = finish_broker(child, broker, session['session_id'], memory, failure)
    collect_response_timings(out, physics)
    storage.validate(out, expected=session['storage_binding'])
    write_new(out / 'results.json', dict(session_id=session['session_id'],
        history=reference(physics / 'history_results.json') if history is not None else None,
        measurement_complete=failure is None, physical_steps=0, complete_task_trials=0,
        wall_sec=time.monotonic() - began, **termination))
    return int(failure is not None)


def start(out, windows_entry_sha256, windows_worker_sha256):
    windows_entry_sha256 = require_sha256(windows_entry_sha256, '--windows-entry-sha256')
    windows_worker_sha256 = require_sha256(windows_worker_sha256, '--windows-worker-sha256')
    control()
    offline = read(OFFLINE_EVIDENCE)
    sigterm_base = Path(__file__).resolve().with_name('receiver_broker_sigterm.py')
    checked_path(dict(path=str(sigterm_base), sha256=SIGTERM_BASE_HASH))
    require(offline['passed'] and offline['candidate_sha256'] == SIGTERM_BASE_HASH
            and offline['primary']['broker_returncode'] == -int(signal.SIGTERM),
            'the unchanged SIGTERM diagnostics need their own offline receipt')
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
    timing_base = Path(__file__).resolve().with_name('receiver_publish_timing.py')
    checked_path(dict(path=str(timing_base), sha256=PREPARED_RECEIVER_HASH))
    kit = CAMPAIGN / 'windows_render_package_r1232/kit'
    checked_path(dict(path=str(kit / 'render-kit.zip'), sha256=REVIEW_KIT_HASH))
    review = read(checked_path(original['windows_local_review_receipt']))
    require(review['reviewed'] and review['files'] == original['worker_files'] == read(kit / 'render-kit.json')['files']
            and review['bundle_sha256'] == REVIEW_KIT_HASH, 'R5 local review binding differs')
    worker_files = dict(review['files'])
    worker_files['windows_render_worker.py'] = windows_worker_sha256
    storage, binding = _storage(out, 'ssd')
    out.mkdir(mode=0o700)
    storage.validate(out, expected=binding)
    physics = out / 'experiments/history/physics'
    physics.parent.mkdir(parents=True)
    helper = out / 'receiver.py'
    helper.write_bytes(Path(__file__).read_bytes())
    attestation = write_new(out / 'windows_timing_attestation.json', dict(schema=1,
        source='operator report of Windows-local offline checks and current entry/worker SHA256',
        historical_inputs=reference(inputs), windows_manifest_hash_not_recomputed=True,
        windows_candidate_bytes_received_by_ubuntu=False, launcher_sha256=windows_entry_sha256,
        worker_files=worker_files, original_r5_local_review=original['windows_local_review_receipt']))
    isolated_manifest = read(manifest)
    isolated_manifest['canonical_source_sha256'][str(helper)] = reference(helper)['sha256']
    isolated_manifest['response_timing_base_manifest'] = reference(manifest)
    timed_manifest_path = out / 'source_manifest_with_response_timing.json'
    write_new(timed_manifest_path, isolated_manifest)
    session = dict(original, session_id='render-' + uuid.uuid4().hex, lifetime_sec=LIFETIME,
        storage_binding=binding, physics_output=str(physics), source_manifest=reference(timed_manifest_path),
        historical_inputs=reference(inputs))
    session.pop('realtime_measurement_plan')
    session.pop('windows_local_review_receipt')
    session.update(original_scene_archive=archive, history_launcher_sha256=windows_entry_sha256,
        windows_timing_attestation=attestation, worker_files=worker_files, ubuntu_timing_base=reference(timing_base),
        offline_sigterm_validation=reference(OFFLINE_EVIDENCE), sigterm_tested_receiver=reference(sigterm_base),
        receiver=reference(helper), port=PORT, codec='r5_level1', maximum_registration_wait_sec=REGISTRATION_WAIT,
        registration_deadline_monotonic_ns=time.monotonic_ns() + int(REGISTRATION_WAIT * 1e9),
        registration_deadline_utc_ns=time.time_ns() + int(REGISTRATION_WAIT * 1e9),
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
                input_manifest_sha256=INPUT_HASH, launcher_sha256=session['history_launcher_sha256'],
                registration_deadline_utc_ns=session['registration_deadline_utc_ns'],
                ready=ready, main_pid=unit['MainPID'], output=str(out)), ensure_ascii=False), flush=True)
            return
        time.sleep(.1)
    raise TimeoutError('no authenticated history listener ready; see owned broker log and journal')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('start', 'supervise', 'serve', 'history'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--windows-entry-sha256', help='required expected Windows launcher SHA256 for a new session')
    parser.add_argument('--windows-worker-sha256', help='required expected Windows worker SHA256 for a new session')
    args = parser.parse_args()
    if args.operation == 'start':
        if args.windows_entry_sha256 is None or args.windows_worker_sha256 is None:
            parser.error('start requires explicit --windows-entry-sha256 and --windows-worker-sha256')
        raise SystemExit(start(args.output, args.windows_entry_sha256, args.windows_worker_sha256))
    if args.windows_entry_sha256 is not None or args.windows_worker_sha256 is not None:
        parser.error('Windows digest options apply only to start')
    raise SystemExit(globals()[args.operation](args.output))
