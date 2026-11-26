"""Network-denied task transport to a bounded, separate simulation CUDA broker."""
import base64
import json
from pathlib import Path
import threading
import time
import uuid

from .gpu_wire import atom, bytes_field, identity, loads, sha, validate_payload, validate_reply


def load_session(path):
    path = Path(path).resolve(strict=True)
    value = loads(path.read_bytes())
    if (value.get('schema') != 1 or value.get('kind') != 'isolated_simulation_cuda_channel'
            or value.get('cpu_fallback') is not False or value.get('hardware_connected') is not False):
        raise ValueError('explicit simulation-only CUDA session required')
    root = Path(value['experiment_root']).resolve(strict=True)
    if root != path.parent / 'experiments' or root.is_symlink():
        raise ValueError('experiment root is not bound to this session directory')
    return value


class CudaChannel:
    def __init__(self, session_path, output, run_id, model_sha256):
        self.session_path = Path(session_path).resolve(strict=True)
        self.session = load_session(self.session_path)
        self.output = Path(output).resolve(strict=True)
        root = Path(self.session['experiment_root'])
        # Exactly experiments/<case>/physics; no arbitrary directory producer/consumer.
        if self.output.parent.parent != root or self.output.name != 'physics':
            raise ValueError('GPU channel must belong to a single isolated experiment output')
        self.spool = self.output / 'gpu_requests'
        self.spool.mkdir(exist_ok=False)
        self.run_id = run_id
        self.model_sha256 = model_sha256
        self.closed = threading.Event()
        self.lock = threading.Lock()
        self.pending = set()
        self.events = (self.output / 'gpu_channel_events.jsonl').open('x', buffering=1)
        self.emit('channel_bound', session_id=self.session['session_id'], run_id=run_id,
                  model_sha256=model_sha256, production_network=False)

    def emit(self, kind, **values):
        with self.lock:
            self.events.write(json.dumps(dict(event=kind, monotonic_ns=time.monotonic_ns(),
                                              utc_ns=time.time_ns(), **values), allow_nan=False) + '\n')

    def health(self):
        if self.closed.is_set():
            raise RuntimeError('SIMULATION_GPU_CHANNEL_CLOSED')
        path = self.output / 'gpu_worker_status.json'
        status = loads(path.read_bytes())
        if (status.get('session_id') != self.session['session_id'] or status.get('status') != 'ready'
                or status.get('expected_runtime') != self.session['expected_runtime']
                or not 0 <= time.monotonic_ns() - status['received_monotonic_ns'] < 6_000_000_000):
            raise RuntimeError('SIMULATION_CUDA_WORKER_NOT_FRESH')
        return status

    def request_bytes(self, client, path, data):
        try:
            status = self.health()  # Actual worker evidence, never a fabricated /health.
            if path == '/health' and data is None:
                return bytes_field(status, 'health_b64', status['health_sha256'])
            if path != '/predict' or not isinstance(data, bytes):
                raise ValueError('only original /health and RGB-D /predict data are supported')
            payload = validate_payload(data)
            timeout = float(client.timeout_sec)
            if not 0 < timeout <= 120:
                raise ValueError('bounded original client timeout required')
        except Exception as exc:
            # A failure before spool publication used to leave no transport
            # evidence. Record the actual error and bounded original bytes.
            evidence = None
            if isinstance(data, bytes) and len(data) <= 16 * 1024 * 1024:
                directory = self.output / 'gpu_rejected_inputs'
                directory.mkdir(exist_ok=True)
                source = directory / (uuid.uuid4().hex + '.json')
                with source.open('xb') as stream:
                    stream.write(data)
                evidence = dict(path=str(source), sha256=sha(data), bytes=len(data))
            self.emit('request_preflight_failed', path=path, error=str(exc),
                      error_type=type(exc).__name__, original_request=evidence,
                      request_published=False)
            raise
        began = time.monotonic_ns()
        job_id = uuid.uuid4().hex
        directory = self.spool / job_id
        directory.mkdir()
        job = dict(schema=1, kind='simulation_rgbd_prediction', session_id=self.session['session_id'],
                   job_id=job_id, run_id=self.run_id, model_sha256=self.model_sha256,
                   request_sha256=sha(data), request_b64=base64.b64encode(data).decode('ascii'),
                   created_monotonic_ns=began, deadline_monotonic_ns=began + int(timeout * 1e9),
                   worker_id=status['worker_id'], cpu_fallback=False)
        identity(job)
        with self.lock:
            self.pending.add(directory)
        atom(directory / 'request.json', job)
        self.emit('request_published', **identity(job), request_id=payload['request_id'],
                  snapshot_stamp_sec=payload['snapshot_stamp_sec'], stamp_sec=payload['stamp_sec'],
                  timeout_sec=timeout, original_url_contacted=False)
        try:
            while not self.closed.is_set():
                now = time.monotonic_ns()
                if now >= job['deadline_monotonic_ns']:
                    raise TimeoutError('SIMULATION_CUDA_ORIGINAL_REQUEST_TIMEOUT')
                response_path = directory / 'response.json'
                if response_path.is_file():
                    reply = loads(response_path.read_bytes())
                    if reply.get('error'):
                        if identity(reply) != identity(job) or reply.get('worker_id') != job['worker_id']:
                            raise ValueError('foreign error reply')
                        raise RuntimeError('SIMULATION_CUDA_WORKER_ERROR: ' + str(reply['error']))
                    raw = validate_reply(reply, job, job['worker_id'])
                    self.emit('response_consumed', job_id=job_id,
                              end_to_end_sec=(now - began) / 1e9, response_sha256=sha(raw))
                    atom(directory / 'consumed.json', dict(monotonic_ns=now, response_sha256=sha(raw)))
                    return raw
                self.closed.wait(min(.02, max(0., (job['deadline_monotonic_ns']-now) / 1e9)))
            raise RuntimeError('SIMULATION_CUDA_CHANNEL_CANCELLED')
        except BaseException as exc:
            atom(directory / 'cancelled.json', dict(error=str(exc), monotonic_ns=time.monotonic_ns()))
            self.emit('request_failed', job_id=job_id, error=str(exc))
            raise
        finally:
            with self.lock:
                self.pending.discard(directory)

    def close(self):
        self.closed.set()
        with self.lock:
            for path in self.pending:
                atom(path / 'cancelled.json', dict(error='task graph closing', monotonic_ns=time.monotonic_ns()))
        self.emit('channel_closed')
