"""Scheduling scope and bounded diagnostics; not physical grasp evidence."""
import json
import sys
import time

import pytest

from simulation_validation.graph_thread_schedule import HandoffCosts, install, validate


@pytest.mark.parametrize('value', [True, -1, 2, .5, .01, .10001, float('nan'), float('inf'), '1', None])
def test_unfrozen_values_are_rejected(value):
    with pytest.raises(ValueError):
        validate(value, True)


@pytest.mark.parametrize('value', [.1, 1])
def test_enabled_contrast_requires_independent_phase(value):
    with pytest.raises(ValueError, match='independent'):
        validate(value, False)
    validate(0, False)


def test_nonisolated_install_rejected(tmp_path, monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX', raising=False)
    with pytest.raises(RuntimeError, match='kernel isolation'):
        install(1, tmp_path, True)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('value', [0, .1, 1])
def test_actual_interpreter_setting_preserves_clock_functions(tmp_path, monkeypatch, value):
    monkeypatch.setenv('INTEGRATED_SANDBOX', '1')
    before = sys.getswitchinterval()
    clocks = (time.time, time.monotonic, time.perf_counter, time.sleep)
    try:
        previous = install(value, tmp_path, True)
        assert previous == before
        assert sys.getswitchinterval() == pytest.approx(value/1000. if value else before, rel=1e-12, abs=1e-15)
        assert clocks == (time.time, time.monotonic, time.perf_counter, time.sleep)
        evidence = json.loads((tmp_path / 'thread_schedule.json').read_text())
        assert evidence['actual_sec'] == sys.getswitchinterval()
        assert not evidence['original_deadlines_changed']
        assert not evidence['asynchronous_commit']
    finally:
        sys.setswitchinterval(before)


def test_diagnostics_are_bounded_and_keep_cpu_distinct_from_elapsed():
    costs = HandoffCosts()
    for i in range(10000):
        costs.record('commit_written', 'active_action', 3_000_000, 50_000, i, i * .002)
    assert len(costs.values) == 1
    row = costs.values['commit_written/active_action']
    assert row['calls'] == row['over_2ms'] == 10000
    assert row['wall_ns'] == 30_000_000_000
    assert row['thread_cpu_ns'] == 500_000_000
    assert row['longest']['index'] == 9999
