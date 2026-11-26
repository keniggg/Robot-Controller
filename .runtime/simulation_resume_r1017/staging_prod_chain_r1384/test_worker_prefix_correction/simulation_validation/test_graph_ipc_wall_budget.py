"""Constructed pipe/clock and fake-owner contracts, never full physical acceptance."""
import argparse
import ast
from copy import deepcopy
import inspect
import io
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from . import graph_process as module
from .graph_process import GraphProcess, validate_graph_ipc_wall_budget, graph_progress_watchdog_sec
from . import direct_graph_pipe as pipe
from .transport import UnavailableBoundary
from .test_graph_process import packet


def scope(**changes):
    return dict(graph_direct_pipe=True, qualified_phase=True, task_clock_mode='physics', **changes)


@pytest.mark.parametrize('value', [True, False, None, '30', 0, -3, 3.01, 29, 31,
                                   float('nan'), float('inf')])
def test_only_frozen_numeric_budgets_are_admitted(value):
    with pytest.raises(ValueError): validate_graph_ipc_wall_budget(value, **scope())


@pytest.mark.parametrize('missing', ['graph_direct_pipe', 'qualified_phase', 'task_clock_mode'])
def test_extended_budget_requires_each_declared_scope(missing):
    flags = scope(); flags[missing] = 'wall' if missing == 'task_clock_mode' else False
    with pytest.raises(ValueError, match='qualified direct-pipe physical-time'):
        validate_graph_ipc_wall_budget(30, **flags)
    assert validate_graph_ipc_wall_budget(3, **flags) == 3.
    assert graph_progress_watchdog_sec(3, **flags) == 5.


def test_distinct_per_call_and_cumulative_no_progress_limits():
    assert validate_graph_ipc_wall_budget(30, **scope()) == 30.
    assert graph_progress_watchdog_sec(30, **scope()) == 32.
    assert 32 < 3 * 30  # Intentionally does not promise three maximum waits.


def fake_clock(now=0.):
    clock = SimpleNamespace(now=now)
    clock.monotonic = lambda: clock.now
    clock.perf_counter_ns = lambda: round(clock.now * 10**9)
    return clock


def pipe_pair():
    read, write = os.pipe(); os.set_blocking(read, False)
    return os.fdopen(read, 'rb', buffering=0), os.fdopen(write, 'wb', buffering=0)


def graph_fixture(selected, response=None):
    request_read, request_write = pipe_pair(); response_read, response_write = pipe_pair()
    graph = GraphProcess.__new__(GraphProcess)
    graph.direct_pipe = True; graph.failure = None; graph.counter = graph.received = 0
    graph.snapshot = {}; graph.costs = {}; graph.last_sensor = None
    graph.graph_ipc_wall_budget_sec = selected
    graph.writer = pipe.DirectWriter(request_write)
    graph.process = SimpleNamespace(stdout=response_read)
    if response is not False:
        value = response or dict(operation='update', index=1, snapshot={'phase': 'fixture-ready'})
        pipe.DirectWriter(response_write).send(value)
    return graph, (request_read, request_write, response_read, response_write)


def test_same_actual_pipe_bytes_default3_fails_opt30_passes_without_world_advance(monkeypatch):
    """Four seconds are fake *host* time; actual OS pipes carry exact sensor bytes."""
    original_arrays, original_meta = packet()
    sensor_copy = {k: v.copy() for k, v in original_arrays.items()}
    worlds = []
    sent_packets = []
    for selected in (3., 30.):
        graph, streams = graph_fixture(selected)
        request_read, request_write, response_read, response_write = streams
        clock = fake_clock()
        world = dict(source_time=29.702, steps=14851, ctrl=[.1] * 8, commits=0)
        worlds.append(deepcopy(world))
        original_receive = pipe.receive
        def delayed_receive(fd, deadline):
            if fd == response_read.fileno(): clock.now = 4.
            return original_receive(fd, deadline)
        with monkeypatch.context() as patch:
            patch.setattr(module, 'time', clock)
            patch.setattr(pipe, 'time', clock)
            patch.setattr(pipe, 'receive', delayed_receive)
            try:
                args = ([.1] * 8, [0.] * 8, world['source_time'], world['steps'],
                        world['ctrl'], (original_arrays, original_meta))
                if selected == 3.:
                    with pytest.raises(TimeoutError, match='TASK_GRAPH_PIPE_TIMEOUT: update'):
                        graph.update(*args, command_sim_time=29.700, physical_aperture_m=.05)
                    assert graph.failure and graph.received == 0
                    count = graph.counter
                    with pytest.raises(RuntimeError): graph.next_command(world['source_time'], world['steps'])
                    assert graph.counter == count  # No old request retry or late ACK reassignment.
                else:
                    graph.update(*args, command_sim_time=29.700, physical_aperture_m=.05)
                    assert graph.snapshot['phase'] == 'fixture-ready' and graph.received == 1
                sent_packets.append(original_receive(request_read.fileno(), clock.now + 1))
                assert world == worlds[-1]
                costs = graph.costs['update']
                assert costs['selected_budget_calls'] == 1 and costs['explicit_timeout_calls'] == 0
                assert costs['total_ns'] == 4_000_000_000
                assert costs['over_original_3s_calls'] == 1
                assert costs['over_original_3s_ns'] == costs['max_over_original_3s_ns'] == 1_000_000_000
            finally:
                for stream in streams: stream.close()
    assert sent_packets[0] == sent_packets[1]  # Budget never becomes a wire/source field.
    row, raw = sent_packets[1]
    assert row['sim_time'] == 29.702 and row['real_steps'] == 14851
    assert row['packet']['meta'] == original_meta
    assert row['command_sim_time'] == 29.700
    assert all(np.array_equal(original_arrays[k], v) for k, v in sensor_copy.items())


@pytest.mark.parametrize('budget,operation,delay', [(120., 'initialize', 61.), (15., 'close', 8.)])
def test_explicit_startup_and_close_do_not_use_selected_budget_or_runtime_overrun_metrics(monkeypatch, budget, operation, delay):
    graph, streams = graph_fixture(30., dict(operation=operation, index=1, snapshot={}))
    clock = fake_clock(); original_receive = pipe.receive
    def delayed_receive(fd, deadline):
        assert deadline == budget
        clock.now = delay
        return original_receive(fd, deadline)
    with monkeypatch.context() as patch:
        patch.setattr(module, 'time', clock); patch.setattr(pipe, 'time', clock)
        patch.setattr(pipe, 'receive', delayed_receive)
        try: graph._call(operation, timeout=budget)
        finally:
            for stream in streams: stream.close()
    costs = graph.costs[operation]
    assert costs['explicit_timeout_calls'] == 1 and costs['selected_budget_calls'] == 0
    assert 'over_original_3s_calls' not in costs


@pytest.mark.parametrize('field,value', [('operation', 'status'), ('index', 2), ('index', '1'),
    ('wire_sequence', 2), ('wire_sequence', '1'), ('payload_size', 1)])
def test_extended_budget_retains_original_response_rejections(monkeypatch, field, value):
    # For wire fields use an exact raw framed response, so the actual decoder validates it.
    import struct
    graph, streams = graph_fixture(30., False)
    response = dict(operation='update', index=1, wire_sequence=1, payload_size=0)
    response[field] = value
    raw = json.dumps(response).encode()
    streams[3].write(struct.pack('!I', len(raw)) + raw + (b'x' if field == 'payload_size' else b''))
    try:
        with pytest.raises(ValueError): graph._call('update')
        assert graph.failure and graph.counter == 1
        with pytest.raises(RuntimeError): graph._call('update')
        assert graph.counter == 1
    finally:
        for stream in streams: stream.close()


@pytest.mark.parametrize('kind,error', [('UnavailableBoundary', UnavailableBoundary), ('ValueError', RuntimeError)])
def test_extended_budget_preserves_child_error_type_and_original_error_record(tmp_path, kind, error):
    graph, streams = graph_fixture(30., dict(operation='update', index=1,
        error=dict(type=kind, message='fixture original rejection'), snapshot={}))
    graph.output = tmp_path
    try:
        with pytest.raises(error, match='fixture original rejection'): graph._call('update')
        saved = json.loads((tmp_path / 'error_000001.json').read_bytes())
        assert saved['error']['type'] == kind and saved['index'] == 1
    finally:
        for stream in streams: stream.close()


@pytest.mark.parametrize('selected', [3., 30.])
def test_constructor_records_explicit_budget_outside_child_graph_options(monkeypatch, tmp_path, selected):
    monkeypatch.setenv('INTEGRATED_SANDBOX', '1')
    class Stream(io.BytesIO):
        def fileno(self): return 123
    class Process:
        def __init__(self, *a, **k): self.stdin = Stream(); self.stdout = Stream(); self.returncode = 0
        def poll(self): return self.returncode
    class Writer:
        def __init__(self, stream): pass
        def metrics(self): return {'fixture': True}
    calls = []
    monkeypatch.setattr(module.subprocess, 'Popen', Process)
    monkeypatch.setattr(module.os, 'set_blocking', lambda *_: None)
    monkeypatch.setattr(pipe, 'DirectWriter', Writer)
    monkeypatch.setattr(GraphProcess, '_call', lambda self, *args, **kwargs: calls.append((args, kwargs)))
    arrays, meta = packet()
    graph = GraphProcess('fixture-config', tmp_path / 'graph', meta, arrays, 'a' * 64,
        graph_direct_pipe=True, graph_ipc_wall_budget_sec=selected,
        closure_phase_qualification=Path('fixture-qualification'), task_clock_mode='physics')
    graph.close()
    saved = json.loads((tmp_path / 'graph_process/configuration.json').read_bytes())
    assert saved['graph_ipc_wall_budget_sec'] == selected
    assert 'graph_ipc_wall_budget_sec' not in saved['options']
    assert calls[0][0][0] == 'initialize' and calls[0][1]['timeout'] == 120.
    startup = json.loads((tmp_path / 'graph_process/startup_readiness.json').read_bytes())
    assert startup['original_update_pipe_timeout_sec'] == 3.
    assert startup['selected_update_pipe_timeout_sec'] == selected
    result = json.loads((tmp_path / 'graph_process/parent_results.json').read_bytes())
    assert result['graph_ipc_wall_budget_sec'] == selected
    assert result['original_graph_ipc_wall_budget_sec'] == 3.
    assert 'not source time' in result['ipc_metrics_clock']


def test_child_response_writer_keeps_its_original_three_second_default(monkeypatch):
    deadlines = []
    clock = fake_clock(10.)
    monkeypatch.setattr(pipe, 'time', clock)
    def blocked(*args): raise BlockingIOError()
    monkeypatch.setattr(pipe, 'os', SimpleNamespace(set_blocking=lambda *_: None, write=blocked))
    def wait(fd, event, deadline):
        deadlines.append(deadline); raise TimeoutError('fixture full pipe')
    monkeypatch.setattr(pipe, '_wait', wait)
    writer = pipe.DirectWriter(SimpleNamespace(fileno=lambda: 123))
    with pytest.raises(TimeoutError): writer.send(dict(operation='fixture'))
    assert deadlines == [13.]


def parsed_cli(monkeypatch, module_name, selected=None, extra=()):
    from importlib import import_module
    target = import_module('.' + module_name, __package__)
    args = [module_name]
    if module_name == 'a_physics_run':
        for name in ('output', 'source-manifest', 'static-scene', 'static-zip', 'publication-root', 'publication-pointer'):
            args += ['--' + name, '/tmp/fixture-' + name]
    else:
        args += ['--static-scene', '/tmp/fixture-scene', '--static-zip', '/tmp/fixture.zip', '--run-id', 'fixture']
    if selected is not None: args += ['--graph-ipc-wall-budget-sec', str(selected)]
    args += list(extra)
    monkeypatch.setattr(sys, 'argv', args)
    return target


@pytest.mark.parametrize('target', ['a_physics_run', 'a_physics_worker'])
@pytest.mark.parametrize('selected', [None, 3., 30.])
def test_actual_cli_parser_guard_and_worker_wiring_without_running_physics(monkeypatch, target, selected):
    extra = ['--graph-direct-pipe', '--closure-phase-qualification', '/tmp/fixture-qualification', '--task-clock', 'physics']
    target_module = parsed_cli(monkeypatch, target, selected, extra)
    found = []
    class Parsed(Exception): pass
    original = validate_graph_ipc_wall_budget
    def stop_after_guard(value, **kwargs):
        original(value, **kwargs); found.append((value, kwargs)); raise Parsed()
    monkeypatch.setattr(module, 'validate_graph_ipc_wall_budget', stop_after_guard)
    with pytest.raises(Parsed): target_module.main()
    assert found[0][0] == (3. if selected is None else selected)
    assert found[0][1] == scope()


@pytest.mark.parametrize('target', ['a_physics_run', 'a_physics_worker'])
@pytest.mark.parametrize('extra', [[], ['--graph-direct-pipe'],
    ['--graph-direct-pipe', '--closure-phase-qualification', '/tmp/fixture-qualification']])
def test_actual_cli_rejects_unqualified_extension_before_file_or_world_access(monkeypatch, target, extra):
    target_module = parsed_cli(monkeypatch, target, 30, extra)
    with pytest.raises(ValueError, match='qualified direct-pipe physical-time'): target_module.main()


def test_worker_selected_budget_reaches_explicit_constructor_keyword():
    from . import a_physics_worker as worker
    tree = ast.parse(inspect.getsource(worker))
    calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name) and node.func.id == 'GraphProcess']
    assert len(calls) == 1
    keyword = next(k for k in calls[0].keywords if k.arg == 'graph_ipc_wall_budget_sec')
    assert ast.dump(keyword.value) == ast.dump(ast.parse('args.graph_ipc_wall_budget_sec', mode='eval').body)
    assert 'graph_ipc_wall_budget_sec' in inspect.signature(GraphProcess.__init__).parameters
    assert 'physical_progress_watchdog_sec' not in {k.arg for k in calls[0].keywords}


@pytest.mark.parametrize('selected', [3., 30.])
def test_run_forwards_only_nondefault_selected_budget_to_worker(selected):
    from . import a_physics_run as run
    tree = ast.parse(inspect.getsource(run))
    forwards = [node for node in ast.walk(tree) if isinstance(node, ast.If)
        and '--graph-ipc-wall-budget-sec' in ast.dump(node)]
    # Use the smallest statement: actual forwarding branch, not the entire main.
    branch = min(forwards, key=lambda node: len(ast.dump(node)))
    env = dict(args=SimpleNamespace(graph_ipc_wall_budget_sec=selected), command=[])
    exec(compile(ast.Module(body=[branch], type_ignores=[]), '<actual-cli-forward>', 'exec'), env)
    assert env['command'] == ([] if selected == 3. else ['--graph-ipc-wall-budget-sec', '30.0'])


@pytest.mark.parametrize('stop,expected', [(None, 'WALL_BUDGET'),
    ({'run_id': 'other', 'reason': 'operator_stop'}, 'STOP_IDENTITY_MISMATCH'),
    ({'run_id': 'fixture', 'reason': 'operator_stop'}, 'OPERATOR_STOP'),
    ({'run_id': 'fixture', 'reason': 'overall_wall_budget'}, 'WALL_BUDGET'),
    ({'run_id': 'fixture', 'reason': 'physical_progress_watchdog_32s'}, 'SUPERVISOR_STOP:physical_progress_watchdog_32s')])
def test_late_return_uses_original_stop_identity_reason_and_deadline_priority(monkeypatch, tmp_path, stop, expected):
    from . import a_physics_worker as worker
    monkeypatch.setattr(worker, 'time', fake_clock(20.))
    if stop is not None: (tmp_path / 'display_stop.json').write_text(json.dumps(stop))
    with pytest.raises(RuntimeError, match=expected): worker.check_stop_deadline(tmp_path, 'fixture', 19.)


@pytest.mark.parametrize('boundary', ['next_command', 'commit_written'])
@pytest.mark.parametrize('reason', ['deadline', 'operator_stop'])
def test_actual_worker_control_prefix_rechecks_late_return_before_next_write_or_step(monkeypatch, tmp_path, boundary, reason):
    from . import a_physics_worker as worker
    clock = fake_clock(10.); monkeypatch.setattr(worker, 'time', clock)
    tree = ast.parse(inspect.getsource(worker))
    loop = next(node for node in ast.walk(tree) if isinstance(node, ast.While)
        and any(isinstance(x, ast.Attribute) and x.attr=='time' and isinstance(x.value, ast.Name) and x.value.id=='data' for x in ast.walk(node.test))
        and 'round_sim_sec' in ast.dump(node.test))
    stop_at = next(i for i, node in enumerate(loop.body) if '_numerical_instability_events' in ast.dump(node))
    prefix = deepcopy(loop.body[:stop_at])
    data = SimpleNamespace(time=1.234, qpos=np.zeros(1), qvel=np.zeros(1), ctrl=np.zeros(1))
    writes = []; steps = []
    def delayed(which):
        if which == boundary:
            if reason == 'deadline': clock.now = 21.
            else: (tmp_path / 'display_stop.json').write_text(json.dumps(dict(run_id='fixture', reason='operator_stop')))
    class Graph:
        def phase(self): return 'FIXTURE_MOTION'
        def next_command(self, *a): delayed('next_command'); return [.1]
        def commit_written(self, *a): delayed('commit_written')
    def command(model, actual, joints, actuators, targets):
        writes.append(targets.copy()); actual.ctrl[:] = targets
    def step(model, actual): steps.append(True); actual.time += .002
    env = dict(output=tmp_path, args=SimpleNamespace(run_id='fixture', closure_phase_qualification=True, main_motion_speed_component=False),
        deadline=20., component=None, graph=Graph(), data=data, np=np, time=clock, total_steps=617,
        c=dict(targets=np.zeros(1), joints=[0], actuators=[0]),
        model=SimpleNamespace(actuator_ctrlrange=np.array([[-1., 1.]])),
        backend=SimpleNamespace(_command_arm_joint_positions=command), mj=SimpleNamespace(mj_step=step),
        check_stop_deadline=worker.check_stop_deadline, controller=0, costs=[], simulated=0.)
    with pytest.raises(RuntimeError, match='WALL_BUDGET' if reason == 'deadline' else 'OPERATOR_STOP'):
        exec(compile(ast.Module(body=prefix, type_ignores=[]), '<actual-owner-prefix>', 'exec'), env)
    assert data.time == 1.234 and env['total_steps'] == 617 and not steps
    assert np.array_equal(data.qpos, [0.]) and np.array_equal(data.qvel, [0.])
    assert len(writes) == (1 if boundary == 'commit_written' else 0)


@pytest.mark.parametrize('selected,threshold', [(3., 5.), (30., 32.)])
def test_real_progress_watchdog_uses_selected_independent_limit_without_fake_progress(tmp_path, selected, threshold):
    from . import a_physics_run as run
    tree = ast.parse(inspect.getsource(run))
    node = next(node for node in ast.walk(tree) if isinstance(node, ast.If)
        and 'last_progress_at' in ast.dump(node.test) and 'progress_watchdog_sec' in ast.dump(node.test))
    for elapsed, expected in [(threshold - .01, False), (threshold + .01, True)]:
        env = dict(time=fake_clock(100. + elapsed), last_progress_at=100., progress_watchdog_sec=threshold, physics=tmp_path)
        assert eval(compile(ast.Expression(body=node.test), '<actual-progress-predicate>', 'eval'), env) is expected
    assert not list(tmp_path.iterdir())
    with pytest.raises(TimeoutError, match='physical_progress_watchdog_%gs' % threshold):
        run.supervise_finalization(tmp_path, 'fixture', 617, 100_000_000_000,
            process_rgbd=False, physical_deadline=1640., deadline=1700., closing_reserve_sec=60.,
            stalled=True, progress_timeout_sec=threshold)
    with pytest.raises(TimeoutError, match='overall_wall_budget'):
        run.supervise_finalization(tmp_path, 'fixture', 617, 1700_000_000_000,
            process_rgbd=False, physical_deadline=1640., deadline=1700., closing_reserve_sec=60.,
            stalled=True, progress_timeout_sec=threshold)
