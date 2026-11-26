"""Bounded final-summary writer component; no algorithm or physics replay."""
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import statistics
import struct
import time

import numpy as np
import pytest

from simulation_validation.evidence import checked_path, plain, reference, write_new
from simulation_validation.graph_summary_writer import write_graph_summary


D = Path(__file__).parent
WRITERS = [('old', write_new), ('candidate', write_graph_summary)]


def same_json_values(left, right):
    """Streaming depth-first comparison: exact types, float bits and list order."""
    frames = [iter([(left, right)])]
    counts = dict(nodes=0, objects=0, arrays=0, floats=0, negative_zero=0)
    while frames:
        try:
            a, b = next(frames[-1])
        except StopIteration:
            frames.pop()
            continue
        assert type(a) is type(b), (type(a).__name__, type(b).__name__)
        counts['nodes'] += 1
        if isinstance(a, dict):
            assert a.keys() == b.keys()
            counts['objects'] += 1
            frames.append(iter(zip(a.values(), map(b.__getitem__, a))))
        elif isinstance(a, list):
            assert len(a) == len(b)
            counts['arrays'] += 1
            frames.append(iter(zip(a, b)))
        elif isinstance(a, float):
            assert math.isfinite(a) and struct.pack('!d', a) == struct.pack('!d', b)
            counts['floats'] += 1
            counts['negative_zero'] += int(a == 0. and math.copysign(1., a) < 0.)
        else:
            assert type(a) in (str, int, bool, type(None)) and a == b
    return counts


def test_actual_sealed_summary_abba_preserves_every_parsed_value(tmp_path):
    prep = json.loads((D / 'PREPARATION.json').read_bytes())
    fixture = checked_path(prep['historical_graph_summary'])
    assert fixture.stat().st_size == prep['historical_graph_summary_bytes'] <= 64 * 1024**2
    # Input load is outside all recorded writer measurements.
    source = json.loads(fixture.read_bytes())
    order = [('A1', 'old', write_new), ('B1', 'candidate', write_graph_summary),
             ('B2', 'candidate', write_graph_summary), ('A2', 'old', write_new)]
    measurements = []
    structure = None
    for block, label, writer in order:
        output = tmp_path / block
        output.mkdir()
        path = output / 'results.json'
        wall = time.perf_counter_ns()
        cpu = time.thread_time_ns()
        result = writer(path, source)
        cpu = time.thread_time_ns() - cpu
        wall = time.perf_counter_ns() - wall
        assert result == reference(path) and path.stat().st_size <= 96 * 1024**2
        loaded = json.loads(path.read_bytes())
        current_structure = same_json_values(source, loaded)
        if structure is None:
            structure = current_structure
        assert current_structure == structure
        del loaded
        measurements.append(dict(block=block, writer=label, wall_ns=wall, thread_cpu_ns=cpu,
            output=result, output_bytes=path.stat().st_size, strict_parsed_equality=True))
    assert sum(row['output_bytes'] for row in measurements) <= 384 * 1024**2
    medians = {label: {key: statistics.median(row[key] for row in measurements if row['writer'] == label)
        for key in ('wall_ns', 'thread_cpu_ns', 'output_bytes')} for label in ('old', 'candidate')}
    improvements = {key: 1. - medians['candidate'][key] / medians['old'][key]
                    for key in ('wall_ns', 'thread_cpu_ns', 'output_bytes')}
    event_arrays = {key: len(source[key]) for key in
        ('service_calls', 'publications', 'received', 'logs', 'callback_timings')
        if key in source and isinstance(source[key], list)}
    report = dict(schema=1, historical_graph_summary=prep['historical_graph_summary'],
        historical_task=1583, active_task_1628_exact_input=False, algorithm_reexecuted=False,
        physical_steps=0, historical_summary_parsed_once=True, input_parse_in_timing=False,
        writer_time_includes_plain_json_exclusive_write_readback_and_sha=True,
        abba_order=[row['block'] for row in measurements], measurements=measurements,
        medians=medians, fractional_improvements=improvements, structure_counts=structure,
        event_arrays_count_and_order_verified=event_arrays, all_parsed_fields_preserved=True,
        performance_screen=dict(minimum_wall_and_thread_cpu_improvement=.20,
            candidate_bytes_must_not_grow=True,
            passed=improvements['wall_ns'] >= .20 and improvements['thread_cpu_ns'] >= .20
                and medians['candidate']['output_bytes'] <= medians['old']['output_bytes']),
        graph_close_deadline_changed=False, full_task_pass_claimed=False,
        jaw_alignment_issue_solved=False)
    assert reference(fixture) == prep['historical_graph_summary']
    write_new(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']) / 'comparison.json', report)


def test_plain_conversion_unicode_arrays_and_float_bits_match(tmp_path):
    @dataclass
    class Fields:
        values: object
        scalar: object
    value = dict(text='补充视角\n𝄞', zero=-0., positive_zero=0., boolean=True,
        integer=2**63+17, tiny=5e-324, largest=float.fromhex('0x1.fffffffffffffp+1023'),
        tuple=(1, 2.), array=np.array([[1., -0.], [np.nextafter(1., 2.), 0.]]),
        object=Fields(np.array([1, 2], dtype=np.int64), np.float32(-0.)),
        empty_list=[], empty_object={}, absent=None)
    expected = plain(value)
    for label, writer in WRITERS:
        path = tmp_path / (label + '.json')
        assert writer(path, value) == reference(path)
        counts = same_json_values(expected, json.loads(path.read_bytes()))
        assert counts['negative_zero'] >= 3


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')], ids=['nan', 'inf', 'negative_inf'])
def test_nonfinite_rejected_before_creation(tmp_path, bad):
    for label, writer in WRITERS:
        path = tmp_path / (label + '.json')
        with pytest.raises(ValueError):
            writer(path, {'array': np.array([1., bad])})
        assert not path.exists()


@pytest.mark.parametrize('label,writer', WRITERS, ids=['old', 'candidate'])
def test_existing_result_is_never_overwritten(tmp_path, label, writer):
    path = tmp_path / (label + '.json')
    original = b'preserved-existing-result\n'
    path.write_bytes(original)
    with pytest.raises(FileExistsError):
        writer(path, {'result': True})
    assert path.read_bytes() == original


@pytest.mark.parametrize('label,writer', WRITERS, ids=['old', 'candidate'])
def test_readback_mismatch_remains_an_error(tmp_path, monkeypatch, label, writer):
    path = tmp_path / (label + '.json')
    original = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda self: b'wrong-readback' if self == path else original(self))
    message = 'result readback differs' if label == 'old' else 'graph summary readback differs'
    with pytest.raises(OSError, match='^' + message + '$'):
        writer(path, {'result': True})


@pytest.mark.parametrize('label,writer', WRITERS, ids=['old', 'candidate'])
def test_unsupported_value_rejected_before_creation(tmp_path, label, writer):
    path = tmp_path / (label + '.json')
    with pytest.raises(TypeError):
        writer(path, {'unsupported': object()})
    assert not path.exists()
