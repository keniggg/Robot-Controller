"""Finite recorder-core contrast; preserved inputs and constructed writer schedule."""
import dataclasses
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
from simulation_validation import arrival_input_capture as baseline
from simulation_validation.evidence import checked_path, reference, write_new

D = Path(__file__).resolve().parent


class FixtureNode:
    pass


def normalized(value, arrays):
    if isinstance(value, list):
        return [normalized(v, arrays) for v in value]
    if isinstance(value, dict):
        return {k: arrays[v]['sha256'] if k == 'array' else normalized(v, arrays)
                for k, v in value.items()}
    return value


def restore(value, arrays):
    if isinstance(value, list):
        return [restore(v, arrays) for v in value]
    if not isinstance(value, dict):
        return value
    if 'array' in value:
        raw = np.load(checked_path(arrays[value['array']]), allow_pickle=False)
        assert raw.dtype.str == value['dtype'] and list(raw.shape) == value['shape']
        strides = tuple(value['original_strides'])
        offsets = [(n - 1) * s for n, s in zip(raw.shape, strides)]
        low = sum(min(0, n) for n in offsets)
        high = sum(max(0, n) for n in offsets) + raw.itemsize
        assert all(n > 0 for n in raw.shape) and 0 < high - low <= baseline.MAX_RECORD_BYTES
        restored = np.ndarray(raw.shape, raw.dtype, bytearray(high - low), offset=-low, strides=strides)
        restored[...] = raw
        restored.setflags(write=value['original_writeable'])
        return restored
    if 'bytes_array' in value:
        return restore(value['bytes_array'], arrays).tobytes()
    if 'tuple' in value:
        return tuple(restore(v, arrays) for v in value['tuple'])
    if 'nonfinite_float' in value:
        return float(value['nonfinite_float'])
    if 'dataclass' in value:
        assert value['dataclass'] in ('Config', 'Candidate', 'Segmentation', 'FrozenReference')
        fields = value['fields']
        cls = dataclasses.make_dataclass(value['dataclass'], list(fields))
        return cls(**{k: restore(v, arrays) for k, v in fields.items()})
    return {k: restore(v, arrays) for k, v in value.items()}


def snapshot(value):
    copied = baseline._Copy()
    structure = copied.value(value)
    arrays = {}
    for name, array in copied.arrays.items():
        stream = io.BytesIO()
        np.save(stream, array, allow_pickle=False)
        arrays[name] = dict(sha256=hashlib.sha256(stream.getvalue()).hexdigest())
    return copied.bytes + len(json.dumps(structure, sort_keys=True, allow_nan=False).encode()), normalized(structure, arrays)


def burst(module, root, name, entries, expected_slots, expected_admitted):
    # Gate is a declared offline schedule injection. The actual enqueue/copy,
    # queue, writer and two-second close implementations remain unchanged.
    ready = threading.Event()
    gate = threading.Event()

    class Gated(module.ArrivalCapture):
        def _install(self):
            pass  # Recorder-core only: no original perception algorithm executed.

        def _writer(self):
            ready.set()
            if not gate.wait(10.):
                self.error('fixture_gate', TimeoutError('finite writer gate expired'))
            super()._writer()

    capture = Gated(SimpleNamespace(UnknownTabletopPerception=FixtureNode), root / name)
    try:
        assert ready.wait(2.) and capture.queue.maxsize == expected_slots
        for entry in entries:
            capture.enqueue(entry['record']['kind'], entry['value'])
        pending = dict(queue_items=capture.queue.qsize(), pending_bytes=capture.pending,
                       admitted=capture.records, dropped=capture.dropped)
        assert pending['admitted'] == expected_admitted
        assert pending['queue_items'] == expected_admitted
        assert pending['dropped'] == len(entries) - expected_admitted
    finally:
        gate.set()
        # Offline draining is outside the original close, not a production wait.
        deadline = time.perf_counter() + 10.
        while capture.pending and time.perf_counter() < deadline:
            time.sleep(.005)
        result = capture.close()
    assert not result['writer_thread_alive_at_seal'] and result['pending_bytes'] == 0
    assert result['durable_records'] == expected_admitted
    assert result['complete'] is (len(entries) == expected_admitted)
    assert result['observer_close_wait_budget_sec'] == 2.
    assert all(e == dict(stage='enqueue', type='ValueError', message='bounded capture overflow')
               for e in result['errors'])
    for receipt, entry in zip(result['receipts'], entries[:expected_admitted]):
        actual = json.loads(checked_path(receipt).read_bytes())
        assert actual['kind'] == entry['record']['kind']
        for ref in actual['arrays'].values():
            checked_path(ref)
        assert normalized(actual['structure'], actual['arrays']) == entry['normalized']
    return dict(name=name, input_indices=[e['record']['index'] for e in entries],
                pending_while_writer_gated=pending, result=reference(root / name / 'results.json'),
                durable_records=result['durable_records'], dropped=result['dropped_records'],
                copy_wall_ns=result['copy_wall_ns'], writer_wall_ns=result['writer_wall_ns'],
                maximum_pending_bytes=result['maximum_pending_bytes'], semantic_and_array_sha_equal=True)


def main():
    root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    fixture = json.loads((D / 'fixture.json').read_bytes())
    checked_path(fixture['source_manifest'])
    assert reference(baseline.__file__) == fixture['observer_source']
    historical = json.loads(checked_path(fixture['historical_result']).read_bytes())
    assert historical['durable_records'] == 91 and historical['dropped_records'] == 19
    spec = importlib.util.spec_from_file_location('simulation_validation.arrival_slots32_candidate', D / 'arrival_input_capture_slots32.py')
    candidate = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = candidate
    spec.loader.exec_module(candidate)
    for name in ('MAX_FRAMES', 'MAX_RECORDS', 'MAX_LEASES', 'MAX_APPEARANCE_CALLS',
                 'MAX_PENDING_BYTES', 'MAX_RECORD_BYTES', 'MAX_TOTAL_BYTES', 'MAX_FREEZE_CALLS', 'CLOSE_WAIT_BUDGET_NS'):
        assert getattr(candidate, name) == getattr(baseline, name)
    entries = []
    for index, ref in enumerate(fixture['records'], 1):
        record = json.loads(checked_path(ref).read_bytes())
        assert record['index'] == index
        value = restore(record['structure'], record['arrays'])
        size, normal = snapshot(value)
        assert normal == normalized(record['structure'], record['arrays'])
        entries.append(dict(record=record, value=value, size=size, normalized=normal))
    assert len(entries) == 91
    groups = [entries[:32], entries[32:64], entries[64:]]
    assert [len(g) for g in groups] == fixture['burst_lengths']
    assert all(sum(e['size'] for e in g) < baseline.MAX_PENDING_BYTES for g in groups)
    began = time.perf_counter()
    cases = []
    for module, slots, case_id in ((baseline, 8, fixture['case_ids'][0]),
                                  (candidate, 32, fixture['case_ids'][1])):
        runs = [burst(module, root, '%s_%d' % (case_id, i), group, slots, min(slots, len(group)))
                for i, group in enumerate(groups)]
        cases.append(dict(case_id=case_id, passed=True, bursts=runs,
                          admitted=sum(r['durable_records'] for r in runs),
                          dropped=sum(r['dropped'] for r in runs)))
    largest = max(entries, key=lambda e: e['size'])
    admitted = baseline.MAX_PENDING_BYTES // largest['size']
    assert 0 < admitted < 31
    negative = burst(candidate, root, fixture['case_ids'][2], [largest] * (admitted + 1), 32, admitted)
    assert negative['pending_while_writer_gated']['queue_items'] < 32
    assert negative['maximum_pending_bytes'] <= baseline.MAX_PENDING_BYTES
    cases.append(dict(case_id=fixture['case_ids'][2], passed=True, burst=negative,
                      repeated_saved_record_index=largest['record']['index'], record_bytes=largest['size']))
    write_new(root / 'replay_results.json', dict(all_passed=True, cases=cases,
        fixture=reference(D / 'fixture.json'), baseline=reference(baseline.__file__), candidate=reference(candidate.__file__),
        reconstructed_saved_records=91, original_missing_records=19, missing_records_recovered=False,
        original_110_call_sequence_replayed=False, writer_schedule='constructed finite gate',
        algorithm_replayed=False, physics_steps=0, hardware_connected=False, full_task_acceptance=False,
        source_time_or_acceptance_changed=False, real_time_acceptance=False, wall_sec=time.perf_counter()-began))
    print(json.dumps(dict(all_passed=True, cases=[c['case_id'] for c in cases])))


if __name__ == '__main__':
    main()
