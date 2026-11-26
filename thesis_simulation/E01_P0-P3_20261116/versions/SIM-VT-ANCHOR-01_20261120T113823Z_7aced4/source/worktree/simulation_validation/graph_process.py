"""Original task graph in a separate, kernel-isolated process.

Only public sensor packets and measured robot feedback cross anonymous pipes.
The world process alone writes actuator controls and calls mj_step. Commands
are acknowledged only after those actual writes. No world model, object truth,
network interface, synthetic clock advance or asynchronous command queue.
"""
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import traceback

import numpy as np

from .evidence import plain, reference, write_new
from .node_pipe import MAX_PAYLOAD, OrderedWriter, read_frame
from .transport import UnavailableBoundary
from .unknown_packet import META_KEYS, CAMERA_KEYS


SENSOR_ARRAYS = frozenset(('color_bgr', 'depth_raw', 'joint_positions',
                           'T_base_camera_link', 'T_tool_camera_link'))
GRAPH_STARTUP_TIMEOUT_SEC = 120.
GRAPH_IPC_WALL_BUDGET_SEC = 3.


def validate_graph_ipc_wall_budget(value, *, graph_direct_pipe, qualified_phase, task_clock_mode):
    """One frozen host-resource contrast, never an application/source-clock limit."""
    if type(value) not in (int, float) or value not in (3., 30.):
        raise ValueError('graph IPC wall budget must be exactly 3 or 30 seconds')
    if type(graph_direct_pipe) is not bool or type(qualified_phase) is not bool:
        raise ValueError('explicit graph IPC scope flags required')
    if value == 30. and not (graph_direct_pipe and qualified_phase and task_clock_mode == 'physics'):
        raise ValueError('30s graph IPC requires qualified direct-pipe physical-time phase')
    return float(value)


def graph_progress_watchdog_sec(value, *, graph_direct_pipe, qualified_phase, task_clock_mode):
    selected = validate_graph_ipc_wall_budget(value, graph_direct_pipe=graph_direct_pipe,
        qualified_phase=qualified_phase, task_clock_mode=task_clock_mode)
    # A separate cumulative no-progress limit, deliberately tighter than three
    # consecutive maximum RPC waits. No fake step/heartbeat is published.
    return 5. if selected == GRAPH_IPC_WALL_BUDGET_SEC else 32.


def validate_metadata(meta):
    if (set(meta) not in (META_KEYS, META_KEYS - {'arrays_sha256'})
            or set(meta.get('camera', {})) != CAMERA_KEYS
            or meta.get('schema') != 1 or meta.get('frame_id') != 'camera_link'
            or type(meta.get('stamp_ns')) is not int or meta['stamp_ns'] <= 0):
        raise ValueError('public sensor metadata allowlist/identity violated')


def encode_packet(packet):
    if packet is None:
        return None, b''
    arrays, meta = packet
    validate_metadata(meta)
    if set(arrays) != SENSOR_ARRAYS:
        raise ValueError('graph pipe permits only the public RGB-D/robot interface')
    description = []
    pieces = []
    size = 0
    for name in sorted(arrays):
        value = np.ascontiguousarray(arrays[name])
        if value.dtype.hasobject or value.dtype.kind not in 'uif' or not np.isfinite(value).all():
            raise ValueError('invalid public sensor array')
        raw = value.tobytes()
        description.append(dict(name=name, dtype=value.dtype.str, shape=list(value.shape),
                                offset=size, size=len(raw)))
        pieces.append(raw)
        size += len(raw)
    if size > MAX_PAYLOAD:
        raise ValueError('public sensor packet exceeds pipe budget')
    return dict(meta=meta, arrays=description), b''.join(pieces)


def decode_packet(description, raw):
    if description is None:
        if raw:
            raise ValueError('payload without sensor description')
        return None
    arrays = {}
    validate_metadata(description['meta'])
    offset = 0
    for item in description['arrays']:
        dtype = np.dtype(item['dtype'])
        shape = item['shape']
        if (item['name'] not in SENSOR_ARRAYS or item['name'] in arrays or dtype.hasobject
                or dtype.kind not in 'uif' or len(shape) > 3
                or any(type(n) is not int or n <= 0 or n > MAX_PAYLOAD for n in shape)):
            raise ValueError('invalid public sensor layout')
        count = 1
        for n in shape:
            count *= n
        size = count * dtype.itemsize
        if size != item['size'] or item['offset'] != offset or offset + size > len(raw):
            raise ValueError('sensor byte layout mismatch')
        arrays[item['name']] = np.frombuffer(raw, dtype=dtype, count=count, offset=offset).reshape(shape).copy()
        if not np.isfinite(arrays[item['name']]).all():
            raise ValueError('nonfinite public sensor value')
        offset += size
    if offset != len(raw) or set(arrays) != SENSOR_ARRAYS:
        raise ValueError('public sensor fields/payload mismatch')
    return arrays, description['meta']


class GraphProcess:
    """Synchronous physical handoff, independent original node callbacks."""
    def __init__(self, config_record, output, meta, arrays, model_sha256,
                 graph_thread_switch_ms=0, graph_direct_pipe=False,
                 graph_ipc_wall_budget_sec=GRAPH_IPC_WALL_BUDGET_SEC, **options):
        if os.environ.get('INTEGRATED_SANDBOX') != '1':
            raise RuntimeError('kernel isolation required')
        from .graph_thread_schedule import validate
        validate(graph_thread_switch_ms, bool(options.get('closure_phase_qualification')))
        if type(graph_direct_pipe) is not bool or (graph_direct_pipe and not options.get('closure_phase_qualification')):
            raise ValueError('direct graph pipe requires explicit independent closure phase')
        self.graph_ipc_wall_budget_sec = validate_graph_ipc_wall_budget(graph_ipc_wall_budget_sec,
            graph_direct_pipe=graph_direct_pipe,
            qualified_phase=bool(options.get('closure_phase_qualification')),
            task_clock_mode=options.get('task_clock_mode', 'wall'))
        self.direct_pipe = graph_direct_pipe
        output = Path(output)
        self.output = output.with_name(output.name + '_process')
        self.output.mkdir()
        self.closed = False
        self.failure = None
        self.counter = 0
        self.received = 0
        self.responses = queue.Queue(maxsize=2)
        self.costs = {}
        self.last_sensor = None
        self.snapshot = dict(phase='initializing', frame_count=0, start_response=None, status={})
        settings = dict(config_record=str(config_record), output=str(output),
                        model_sha256=model_sha256,
                        graph_thread_switch_ms=graph_thread_switch_ms,
                        graph_direct_pipe=graph_direct_pipe,
                        graph_ipc_wall_budget_sec=self.graph_ipc_wall_budget_sec,
                        options={k: str(v) if isinstance(v, Path) else plain(v) for k, v in options.items()})
        config = self.output / 'configuration.json'
        write_new(config, dict(settings, hardware_connected=False, transport='anonymous pipes',
                              source_clock='actual parent mj_step time only',
                              task_clock_mode=options.get('task_clock_mode','wall'),
                              wall_clock='unmodified host clocks for pipe watchdogs and timing records'))
        self.stderr = (self.output / 'stderr.log').open('xb')
        self.process = subprocess.Popen([sys.executable, '-B', '-s', '-m', __name__, str(config)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.stderr, bufsize=0,
            close_fds=True, env=dict(os.environ, MUJOCO_GL='disable'))
        if self.direct_pipe:
            from .direct_graph_pipe import DirectWriter
            self.writer = DirectWriter(self.process.stdin)
            os.set_blocking(self.process.stdout.fileno(), False)
            self.reader = None
        else:
            self.writer = OrderedWriter(self.process.stdin)
            self.reader = threading.Thread(target=self._read, name='original-task-graph-pipe-reader', daemon=True)
            self.reader.start()
        started=time.monotonic()
        startup=dict(timeout_sec=GRAPH_STARTUP_TIMEOUT_SEC,
            scope='graph/model/qualification loading before physical stepping',
            original_update_pipe_timeout_sec=3.,
            selected_update_pipe_timeout_sec=self.graph_ipc_wall_budget_sec,
            prediction_request_deadline_changed=False)
        try:
            description, raw = encode_packet((arrays, meta))
            self._call('initialize', dict(packet=description), raw, timeout=GRAPH_STARTUP_TIMEOUT_SEC)
            self.last_sensor = int(meta['stamp_ns'])
            startup['ready']=True
        except BaseException as exc:
            startup.update(ready=False,error=repr(exc))
            self.close()
            raise
        finally:
            startup['wall_sec']=time.monotonic()-started
            write_new(self.output/'startup_readiness.json',startup)

    def _read(self):
        try:
            while True:
                row, raw = read_frame(self.process.stdout)
                if raw or row['wire_sequence'] != self.received + 1:
                    raise ValueError('graph response payload/sequence mismatch')
                self.received = row['wire_sequence']
                self.responses.put_nowait(row)
                if row.get('operation') == 'close':
                    return
        except BaseException as exc:
            if not self.closed:
                self.failure = repr(exc)

    def _call(self, operation, fields=None, raw=b'', timeout=None):
        if self.failure:
            raise RuntimeError('TASK_GRAPH_PROCESS_FAILED: '+self.failure)
        selected_budget = timeout is None
        if selected_budget:
            timeout = getattr(self, 'graph_ipc_wall_budget_sec', GRAPH_IPC_WALL_BUDGET_SEC)
        began = time.perf_counter_ns()
        self.counter += 1
        index = self.counter
        deadline = time.monotonic() + timeout
        sent_at = received_at = None
        try:
            if getattr(self, 'direct_pipe', False):
                from .direct_graph_pipe import receive
                self.writer.send(dict(operation=operation, index=index, **(fields or {})), raw, deadline=deadline)
                sent_at = time.perf_counter_ns()
                response, payload = receive(self.process.stdout.fileno(), deadline)
                received_at = time.perf_counter_ns()
                if payload or response['wire_sequence'] != self.received + 1:
                    raise ValueError('graph response payload/sequence mismatch')
                self.received = response['wire_sequence']
            else:
                self.writer.send(dict(operation=operation, index=index, **(fields or {})), raw)
            while not getattr(self, 'direct_pipe', False):
                try:
                    response = self.responses.get(timeout=min(.05, max(.001, deadline-time.monotonic())))
                    break
                except queue.Empty:
                    if self.failure or self.writer.failure or self.process.poll() is not None:
                        raise RuntimeError('TASK_GRAPH_PROCESS_FAILED: ' + str(
                            self.failure or self.writer.failure or self.process.returncode))
                    if time.monotonic() >= deadline:
                        self.failure='TASK_GRAPH_PIPE_TIMEOUT: '+operation
                        raise TimeoutError('TASK_GRAPH_PIPE_TIMEOUT: ' + operation)
            if response.get('index') != index or response.get('operation') != operation:
                raise ValueError('graph response operation/index mismatch')
            self.snapshot.update(response.get('snapshot', {}))
            if response.get('error'):
                error = response['error']
                write_new(self.output / ('error_%06d.json' % index), response)
                if error['type'] == 'UnavailableBoundary':
                    raise UnavailableBoundary(error['message'])
                raise RuntimeError('TASK_GRAPH_CHILD_ERROR: ' + error['message'])
            return response.get('value')
        except TimeoutError:
            self.failure = 'TASK_GRAPH_PIPE_TIMEOUT: ' + operation
            if hasattr(self, 'output'):
                from .graph_failure_evidence import capture_timeout
                self.timeout_evidence = capture_timeout(self.output, self.process,
                    operation=operation, index=index, fields=fields or {}, raw=raw,
                    timeout_sec=timeout)
            raise TimeoutError(self.failure)
        except (EOFError, BrokenPipeError, ValueError) as exc:
            self.failure = 'TASK_GRAPH_PROCESS_FAILED: ' + repr(exc)
            raise
        finally:
            values = self.costs.setdefault(operation, dict(calls=0, total_ns=0, max_ns=0))
            elapsed = time.perf_counter_ns()-began
            values['calls'] += 1
            values['total_ns'] += elapsed
            values['max_ns'] = max(values['max_ns'], elapsed)
            values['selected_budget_calls'] = values.get('selected_budget_calls', 0) + int(selected_budget)
            values['explicit_timeout_calls'] = values.get('explicit_timeout_calls', 0) + int(not selected_budget)
            if selected_budget:
                overrun = max(0, elapsed - round(GRAPH_IPC_WALL_BUDGET_SEC * 1e9))
                values['over_original_3s_calls'] = values.get('over_original_3s_calls', 0) + int(overrun > 0)
                values['over_original_3s_ns'] = values.get('over_original_3s_ns', 0) + overrun
                values['max_over_original_3s_ns'] = max(values.get('max_over_original_3s_ns', 0), overrun)
            if received_at is not None:
                values['send_ns'] = values.get('send_ns', 0) + sent_at - began
                values['response_wait_read_ns'] = values.get('response_wait_read_ns', 0) + received_at - sent_at
                values['response_validation_ns'] = values.get('response_validation_ns', 0) + time.perf_counter_ns() - received_at

    @property
    def frame_count(self):
        return self.snapshot['frame_count']

    @property
    def start_response(self):
        return self.snapshot['start_response']

    @property
    def latest_observation_preflight(self):
        return self.snapshot.get('latest_observation_preflight')

    def next_command(self, sim_time, real_steps):
        return self._call('next_command', dict(sim_time=sim_time, real_steps=real_steps))

    def commit_written(self, actual_targets, sim_time, real_steps):
        self._call('commit_written', dict(actual_targets=plain(actual_targets),
                                          sim_time=sim_time, real_steps=real_steps))

    def update(self, positions, velocities, sim_time, real_steps, held_command, packet, command_sim_time=None,
               *, physical_aperture_m=None):
        # Repeated references to the same camera exposure are not new messages.
        # BracketedSensorDelivery already deduplicates the identical stamp.
        # Its pending packet remains in the child until measured feedback brackets it.
        if packet is not None and int(packet[1]['stamp_ns']) == self.last_sensor:
            packet = None
        description, raw = encode_packet(packet)
        self._call('update', dict(positions=plain(positions), velocities=plain(velocities),
            sim_time=sim_time, real_steps=real_steps, held_command=plain(held_command),
            packet=description, command_sim_time=command_sim_time,
            physical_aperture_m=physical_aperture_m), raw)
        if packet is not None:
            self.last_sensor = int(packet[1]['stamp_ns'])

    def phase(self):
        return self.snapshot['phase']

    def status(self):
        if not self.closed and not self.failure:
            self._call('status')
        return self.snapshot['status']

    def close(self):
        if self.closed:
            return
        error = None
        try:
            if self.process.poll() is None and not self.failure:
                self._call('close', timeout=15.)
                self.writer.close()
                self.process.wait(timeout=3.)
        except BaseException as exc:
            error = repr(exc)
        finally:
            self.closed = True
            if self.process.poll() is None:
                self.process.kill()
                self.process.wait()
            if self.reader is not None:
                self.reader.join(2.)
            self.process.stdin.close()
            self.process.stdout.close()
            self.stderr.close()
            write_new(self.output/'parent_results.json', dict(requests=self.counter,
                returncode=self.process.returncode, failure=self.failure, shutdown_error=error,
                writer=self.writer.metrics(), synchronous_ipc_wall=self.costs,
                graph_ipc_wall_budget_sec=getattr(self, 'graph_ipc_wall_budget_sec', GRAPH_IPC_WALL_BUDGET_SEC),
                original_graph_ipc_wall_budget_sec=GRAPH_IPC_WALL_BUDGET_SEC,
                ipc_metrics_clock='real host perf_counter_ns; includes child work, wait and timeout diagnostics; not source time',
                over_original_3s_scope='default per-call budget only; explicit startup120/close15 excluded; not realtime acceptance',
                includes_child_work_and_wait=True, snapshot=self.snapshot, hardware_connected=False))


def child_main(configuration):
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    config = Path(configuration)
    settings = json.loads(config.read_bytes())
    from .graph_failure_evidence import install_stack_capture, close_stack_capture
    stack_capture = install_stack_capture(config.parent)
    from .process_affinity import apply_role
    apply_role('graph',config.parent)
    from .graph_thread_schedule import install, HandoffCosts
    previous_switch = install(settings.get('graph_thread_switch_ms', 0), config.parent,
                              bool(settings['options'].get('closure_phase_qualification')))
    handoff_costs = HandoffCosts()
    if settings.get('graph_direct_pipe', False):
        if not settings['options'].get('closure_phase_qualification'):
            raise ValueError('direct graph pipe requires independent closure phase')
        from .direct_graph_pipe import DirectWriter
        writer = DirectWriter(sys.stdout.buffer)
    else:
        writer = OrderedWriter(sys.stdout.buffer)
    sys.stdout = sys.stderr
    graph = None
    received = 0
    failure = None
    expected_stop = None
    began = time.monotonic_ns()
    cpu = time.process_time_ns()
    from .production_sensor_graph import ProductionSensorGraph
    try:
        while True:
            row, raw = read_frame(sys.stdin.buffer)
            if row['wire_sequence'] != received+1 or row['index'] != received+1:
                raise ValueError('graph parent sequence mismatch')
            received += 1
            operation = row['operation']
            error = None
            value = None
            operation_wall = time.perf_counter_ns()
            operation_cpu = time.thread_time_ns()
            try:
                if operation == 'initialize' and graph is None:
                    arrays, meta = decode_packet(row['packet'], raw)
                    graph = ProductionSensorGraph(settings['config_record'], settings['output'],
                        meta, arrays, settings['model_sha256'], **settings['options'])
                    write_new(config.parent/'runtime.json', dict(pid=os.getpid(),
                        net_namespace=os.readlink('/proc/self/ns/net'),
                        original_graph_source=reference(Path(__file__).with_name('production_sensor_graph.py')),
                        hardware_connected=False, rendering=False, physics_steps=0))
                elif operation == 'update' and graph is not None:
                    graph.update(row['positions'], row['velocities'], row['sim_time'], row['real_steps'],
                        row['held_command'], decode_packet(row['packet'], raw), row['command_sim_time'],
                        physical_aperture_m=row['physical_aperture_m'])
                elif raw:
                    raise ValueError('unexpected graph operation payload')
                elif operation == 'next_command' and graph is not None:
                    value = graph.next_command(row['sim_time'], row['real_steps'])
                elif operation == 'commit_written' and graph is not None:
                    graph.commit_written(row['actual_targets'], row['sim_time'], row['real_steps'])
                elif operation == 'status' and graph is not None:
                    pass
                elif operation == 'close':
                    if graph is not None:
                        graph.close()
                else:
                    raise ValueError('invalid graph operation/state')
            except BaseException as exc:
                error = dict(type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc())
                from .closure_endpoint_handoff import expected_control_stop
                handoff=getattr(graph,'endpoint_handoff',None)
                if expected_stop is None and expected_control_stop(graph,operation,exc):
                    expected_stop=dict(kind='authenticated_closure_endpoint_control_stop',operation=operation,
                        request_index=row['index'],source_ns=graph.bus.now_ns,real_steps=row.get('real_steps'),
                        endpoint=graph.closure_endpoint,terminal_handoff=handoff.stop,error=error,
                        original_traceback_preserved=True,task_success_changed=False)
                else:
                    failure = failure or error
            measured_cpu = time.thread_time_ns() - operation_cpu
            measured_wall = time.perf_counter_ns() - operation_wall
            active = graph is not None and getattr(getattr(graph, 'execution', None), 'active', None)
            handoff_costs.record(operation, 'active_action' if active else 'other',
                                 measured_wall, measured_cpu, row['index'], row.get('sim_time'))
            response_wall = time.perf_counter_ns()
            response_cpu = time.thread_time_ns()
            snapshot = dict(phase=graph.phase(), frame_count=graph.frame_count,
                            start_response=graph.start_response) if graph is not None else {}
            if graph is not None and (operation in ('initialize', 'status', 'close') or error):
                snapshot['status'] = graph.status()
                preflight=getattr(graph,'latest_observation_preflight',None)
                snapshot['latest_observation_preflight']=({k:preflight[k] for k in (
                    'source_stamp_ns','returned','geometry_ok','tabletop_candidate_count',
                    'exception','phase','request_id') if k in preflight} if preflight else None)
            writer.send(dict(operation=operation, index=row['index'], value=plain(value),
                             snapshot=snapshot, error=error))
            handoff_costs.record(operation + ':response', 'active_action' if active else 'other',
                time.perf_counter_ns()-response_wall, time.thread_time_ns()-response_cpu,
                row['index'], row.get('sim_time'))
            if operation == 'close':
                break
    except BaseException as exc:
        failure = failure or dict(type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc())
    finally:
        if graph is not None:
            graph.close()
        write_new(config.parent/'child_results.json', dict(requests=received, failure=failure, expected_stop=expected_stop,
            wall_sec=(time.monotonic_ns()-began)/1e9, process_cpu_sec=(time.process_time_ns()-cpu)/1e9,
            operation_costs=handoff_costs.values, response_writer=writer.metrics(),
            hardware_connected=False, live_world_physics_steps=0))
        writer.close()
        sys.setswitchinterval(previous_switch)
        close_stack_capture(stack_capture)
    return 0 if failure is None else 1


if __name__ == '__main__':
    raise SystemExit(child_main(sys.argv[1]))
