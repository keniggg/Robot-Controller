"""Compare one sampling clock using exact saved detached prediction rows."""
from collections import deque
import gzip
import importlib.util
import json
import os
from pathlib import Path
import sys
import time
from types import FunctionType, SimpleNamespace

import numpy as np

from simulation_validation import prediction_feedback as baseline
from simulation_validation.a_twin_evaluator import PredictionStop, _Rollout
from simulation_validation.evidence import checked_path, reference, write_new
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


def load_candidate(ref):
    name = 'simulation_validation._stationary_clock_contrast'
    spec = importlib.util.spec_from_file_location(name, checked_path(ref))
    if spec is None or spec.loader is None:
        raise RuntimeError('candidate import unavailable')
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def trace_rows(ref, windows):
    path = checked_path(ref)
    rows = {}
    with gzip.open(path, 'rt') as stream:
        for line in stream:
            row = json.loads(line)
            step = row['step']
            if any(first <= step <= last for first, last in windows):
                if step in rows:
                    raise ValueError('duplicate archived prediction step')
                rows[step] = row
            if step > max(last for _, last in windows):
                break
    if set(rows) != {step for first, last in windows for step in range(first, last + 1)}:
        raise ValueError('missing archived prediction steps')
    for row in rows.values():
        assert round(row['simulation_time_sec'] * 1e9) == row['step'] * 2_000_000
    checked_path(ref)
    return rows


class RecordedRollout:
    def __init__(self, rows, start, last, fk, output, stall, watchdog):
        self.rows = rows
        self.start = start
        self.last = last
        self.stall = stall
        self.trip_watchdog = watchdog
        self.wall_delay_sec = 0.
        self.poll_context_calls = 0
        self.np = np
        self.m = SimpleNamespace(opt=SimpleNamespace(timestep=.002))
        self.d = SimpleNamespace(qpos=None, ctrl=None, time=0.)
        self.owner = SimpleNamespace(fk=fk, arm_names=tuple(fk.names))
        self.qadr = self.actuators = np.arange(8)
        self.output = output
        self.output.mkdir()
        self.cancel_requested = None
        self.deadline = time.monotonic() + 90.
        self.reference_history = deque()
        self.archive_rows_consumed = 0
        for step in range(start - 251, start + 1):
            self._read_row(step)
        self.targets = self.d.ctrl.copy()

    def _read_row(self, step):
        if step > self.last:
            raise AssertionError('frozen source window exhausted')
        row = self.rows[step]
        self.steps = step
        self.d.qpos = np.array(row['qpos'][:8])
        self.d.ctrl = np.array(row['ctrl'])
        self.d.time = row['simulation_time_sec']
        stamp = round(self.d.time * 1e9)
        self.reference_history.append(dict(step=step, simulation_time_ns=stamp,
             qpos=self.d.qpos.copy(), ctrl=self.d.ctrl.copy()))
        while len(self.reference_history) > 1 and self.reference_history[1]['simulation_time_ns'] < stamp - 500_000_000:
            self.reference_history.popleft()
        self.archive_rows_consumed += 1

    def frozen_fixture_wall(self):
        elapsed = (self.steps - self.start) * .0002
        return self.wall_delay_sec + elapsed

    def advance(self, targets, phase):
        if phase != 'approach_reference_hold' or not np.array_equal(targets, self.targets):
            raise AssertionError('sampler requested a changed control or phase')
        self._read_row(self.steps + 1)

    def check_time(self):
        if self.steps == self.start + 25:
            self.poll_context_calls += 1
            # Once advance has refreshed the first 50ms window, the next
            # separate validation begins. An injected stall expires wall time
            # there without changing its measured or commanded archive rows.
            if self.poll_context_calls == 2:
                self.wall_delay_sec = self.stall
                if self.trip_watchdog:
                    self.deadline = time.monotonic() - 1.
        _Rollout.check_time(self)

    def capture_stable_prediction_reference(self, *, phase):
        return _Rollout.capture_stable_prediction_reference(self, phase=phase)


def with_fixture_wall(module, rollout):
    """Bind only the original method's monotonic for deterministic replay."""
    original_import = module.original_module

    def load(name, path):
        original = original_import(name, path).MotionGateway._endpoint_following_snapshot
        namespace = dict(original.__globals__)
        namespace['time'] = SimpleNamespace(monotonic=rollout.frozen_fixture_wall)
        method = FunctionType(original.__code__, namespace, original.__name__, original.__defaults__, original.__closure__)
        method.__kwdefaults__ = original.__kwdefaults__
        return SimpleNamespace(MotionGateway=SimpleNamespace(_endpoint_following_snapshot=method))
    module.original_module = load
    return original_import


def main():
    if os.environ.get('INTEGRATED_SANDBOX') != '1' or (
            os.readlink('/proc/self/ns/net') == os.environ['INTEGRATED_HOST_NET_NS']):
        raise RuntimeError('independent kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    criteria = read(dict(path=sys.argv[1], sha256=sys.argv[2]))
    historical = read(criteria['historical_accept'])
    historical_reject = read(criteria['historical_expired'])
    historical_sample = read(criteria['historical_sample'])['stable_capture']
    assert historical['passed'] and historical['start_step'] == 49886 and historical['end_step'] == 50061
    assert historical_reject['passed'] is False and historical_reject['end_step'] == 49911
    assert 'sampling deadline expired during context validation' in historical_reject['error']['message']
    assert historical_reject['wall_sec'] > 2.0
    params = read(criteria['parameter_record'])['parameters']
    fk = SerialUrdfFk(params['/robot_description'], tuple(f'Joint{i}' for i in range(1, 7)))
    candidate = load_candidate(criteria['candidate'])
    windows = [tuple(window) for window in criteria['source_step_windows']]
    rows = trace_rows(criteria['saved_prediction_trace'], windows)
    cases = []
    samples = {}
    for case in criteria['cases']:
        label = case['case']
        use_candidate = case['clock'] == 'prediction'
        module = candidate if use_candidate else baseline
        fixture = RecordedRollout(rows, case['first_step'], case['last_step'], fk,
             output / label, case['injected_wall_delay_sec'], case['expire_outer_watchdog'])
        original_import = with_fixture_wall(module, fixture)
        sample = None
        error = None
        try:
            options = dict(prediction_source_clock=True) if use_candidate else {}
            sample = module.wait_stationary_prediction(fixture, 'approach', **options)
        except (PredictionStop, ValueError, RuntimeError) as exc:
            error = dict(type=type(exc).__name__, cause=str(exc), code=getattr(exc, 'code', None))
        finally:
            module.original_module = original_import
        audit = reference(fixture.output/'approach_stationary_sampling.json')
        if sample is not None:
            samples[label] = {key: value for key, value in sample.items() if key != 'original_bounded_sampler'}
        checks = dict(expected_acceptance=(sample is not None) == case['expected_accepted'],
            expected_terminal_step=fixture.steps == case['expected_terminal_step'],
            expected_error=(error is None if not case['expected_error'] else
                bool(error and case['expected_error'] in error['cause'])),
            one_clock_changed_using_same_source_sampler=True)
        cases.append(dict(case=case, checks=checks, passed=all(checks.values()),
            error=error, audit=audit, source_terminal_step=fixture.steps,
            fixture_wall_elapsed_sec=fixture.frozen_fixture_wall(),
            recorded_rows_consumed=fixture.archive_rows_consumed))
    expected = {key: value for key, value in historical_sample.items() if key != 'original_bounded_sampler'}
    match = set(samples) == {'wall_fast', 'prediction_fast', 'prediction_slow'} and all(
        sample == expected for sample in samples.values())
    report = dict(schema=1, criteria=reference(Path(sys.argv[1])), cases=cases,
        exact_original_stationary_sample_preserved=match, recorded_input_replay=True,
        real_wall_injection=False, synthetic_wall_context_delay=True,
        commands_submitted=0, physical_steps=0, hardware_connected=False, live_acceptance=False,
        passed=match and all(row['passed'] for row in cases))
    write_new(output/'comparison.json', report)
    return 0 if report['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
