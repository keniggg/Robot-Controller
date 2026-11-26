"""Supervisor reads real constructed records; no processes or physics starts."""
import ast
import json
from pathlib import Path

import pytest

from . import a_physics_run, sensor_finalization as sealing
from .test_runtime_finalization_wiring import owned_records, publish_progress


def supervise(output, now_ns, *, live=False, deadline=200., watchdog=None):
    return a_physics_run.supervise_finalization(output, 'owned', 100, now_ns,
        process_rgbd=True, physical_deadline=140., deadline=deadline,
        closing_reserve_sec=60., watchdog=watchdog, live_observation_clock=live)


def test_explicit_fixture_time_does_not_read_live_clock_or_accept_future_publication(tmp_path, monkeypatch):
    expected = owned_records(tmp_path, origin=100_000_000_000)
    publish_progress(tmp_path, expected, done=106_000_000_000, now=108_000_000_000)
    def forbidden_live_clock(): raise AssertionError('explicit fixture sampled live time')
    monkeypatch.setattr(sealing.time, 'monotonic_ns', forbidden_live_clock)
    with pytest.raises(ValueError, match='future or invalid finalization observation clock'):
        supervise(tmp_path, 107_000_000_000)
    watch = supervise(tmp_path, 108_000_000_000)
    assert watch.last_counts == (1, 0, 10)
    assert watch.last_completed_ns == 106_000_000_000


def test_live_supervisor_observes_after_concurrent_read_and_keeps_same_watchdog(tmp_path, monkeypatch):
    expected = owned_records(tmp_path, origin=100_000_000_000)
    publish_progress(tmp_path, expected, done=106_000_000_000, now=107_000_000_000)
    progress_path = tmp_path/'sensor_process/finalization_progress.json'
    read = sealing.read_record
    clock, events = [107_000_000_000], []
    def concurrent_read(path):
        if Path(path) == progress_path:
            clock[0] = 108_000_000_000
            publish_progress(tmp_path, expected, done=106_000_000_000, now=clock[0])
            events.append('read')
        return read(path)
    def post_read_clock():
        events.append('clock')
        return clock[0]
    monkeypatch.setattr(sealing, 'read_record', concurrent_read)
    monkeypatch.setattr(sealing.time, 'monotonic_ns', post_read_clock)
    watch = supervise(tmp_path, 107_000_000_000, live=True)
    assert events == ['read', 'clock', 'clock']
    assert watch.last_completed_ns == 106_000_000_000
    events.clear()
    assert supervise(tmp_path, 107_000_000_000, live=True, watchdog=watch) is watch
    assert events == ['read', 'clock', 'clock']
    assert watch.expected == expected


def test_live_supervisor_does_not_admit_genuinely_future_progress(tmp_path, monkeypatch):
    expected = owned_records(tmp_path, origin=100_000_000_000)
    publish_progress(tmp_path, expected, done=106_000_000_000, now=108_000_000_001)
    monkeypatch.setattr(sealing.time, 'monotonic_ns', lambda: 108_000_000_000)
    with pytest.raises(ValueError, match='future or invalid finalization observation clock'):
        supervise(tmp_path, 107_000_000_000, live=True)


@pytest.mark.parametrize('after_read', [107_999_999_999, 108_000_000_000, 108_000_000_001])
def test_post_read_clock_cannot_extend_overall_wall_deadline(tmp_path, monkeypatch, after_read):
    expected = owned_records(tmp_path, origin=100_000_000_000)
    publish_progress(tmp_path, expected, done=106_000_000_000, now=107_000_000_000, completed=True, files=2)
    clock = [107_000_000_000]
    read = sealing.read_record
    def slow_read(path):
        result = read(path)
        if Path(path).name == 'finalization_progress.json': clock[0] = after_read
        return result
    monkeypatch.setattr(sealing, 'read_record', slow_read)
    monkeypatch.setattr(sealing.time, 'monotonic_ns', lambda: clock[0])
    if after_read >= 108_000_000_000:
        with pytest.raises(TimeoutError, match='overall_wall_budget'):
            supervise(tmp_path, 107_000_000_000, live=True, deadline=108.)
    else:
        assert supervise(tmp_path, 107_000_000_000, live=True, deadline=108.).completed


def test_overall_budget_expired_before_read_still_stops_without_reading(tmp_path, monkeypatch):
    def forbidden_read(*args): raise AssertionError('read after overall deadline')
    monkeypatch.setattr(sealing, 'observe', forbidden_read)
    with pytest.raises(TimeoutError, match='overall_wall_budget'):
        supervise(tmp_path, 200_000_000_000, live=True)


def test_both_actual_supervisor_call_sites_use_post_read_observation_clock():
    tree = ast.parse(Path(a_physics_run.__file__).read_bytes())
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    calls = [n for n in ast.walk(main) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'supervise_finalization']
    assert len(calls) == 2
    assert all(any(k.arg == 'live_observation_clock' and isinstance(k.value, ast.Constant)
        and k.value.value is True for k in call.keywords) for call in calls)
    assert sum(any(k.arg == 'stalled' and isinstance(k.value, ast.Constant)
        and k.value.value is True for k in call.keywords) for call in calls) == 1
