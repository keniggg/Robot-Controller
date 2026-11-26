"""Finite diagnostic-codec checks; stored verdicts are inputs, never recomputed."""
from dataclasses import make_dataclass
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation.evidence import checked_path, plain, reference, write_new
import simulation_validation.planning_diagnostics as baseline

D = Path(__file__).parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
G = C/'link_r1565/experiments/clock_full_r1567/physics/production_graph'


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


codec = load('simulation_validation.support_diagnostic_codec', D/'support_diagnostic_codec.py')
candidate = load('simulation_validation._support_diagnostic_candidate', D/'planning_diagnostics_candidate.py')


def recorder(module, root, stamp=123_000_000_017):
    root.mkdir()
    value = module.PlanningDiagnostics.__new__(module.PlanningDiagnostics)
    value.output = root
    value.bus = SimpleNamespace(now_ns=stamp)
    value.lock = threading.RLock()
    value.observation_support_count = 0
    value.observation_support_record_errors = []
    value.instrumentation_wall_ns = 0
    value.closed = False
    return value


def restore_messages(value):
    """Legacy wire bytes suffice to recover ROS messages, unlike array dtypes."""
    if isinstance(value, dict):
        keys = {'ros_message_type', 'ros_message_md5', 'serialized_hex', 'serialized_sha256'}
        if set(value) == keys:
            from roslib.message import get_message_class
            cls = get_message_class(value['ros_message_type'])
            assert cls is not None and cls._md5sum == value['ros_message_md5']
            raw = bytes.fromhex(value['serialized_hex'])
            assert hashlib.sha256(raw).hexdigest() == value['serialized_sha256']
            msg = cls().deserialize(raw)
            stream = io.BytesIO(); msg.serialize(stream)
            assert stream.getvalue() == raw
            return msg
        return {key: restore_messages(item) for key, item in value.items()}
    if isinstance(value, list):
        return [restore_messages(item) for item in value]
    return value


def measured_legacy_writer(stages, probes):
    """Same write_new expressions/checks, separated once at their boundaries.

    This instrumented writer is component-only, applied only to the old
    recorder. Its exact output bytes are compared against the original file.
    """
    def timed(name, fn):
        wall, cpu = time.perf_counter_ns(), time.thread_time_ns()
        try: return fn()
        finally:
            row = stages.setdefault(name, dict(calls=0, wall_ns=0, thread_cpu_ns=0))
            row['calls'] += 1
            row['wall_ns'] += time.perf_counter_ns()-wall
            row['thread_cpu_ns'] += time.thread_time_ns()-cpu
    def write(path, value):
        probes['writer_entry_wall_ns'] = time.perf_counter_ns()
        probes['writer_entry_cpu_ns'] = time.thread_time_ns()
        values = timed('write_new_plain', lambda: plain(value))
        raw = timed('json_encode', lambda: (json.dumps(values, ensure_ascii=False,
            sort_keys=True, indent=2, allow_nan=False)+'\n').encode('utf-8'))
        def output():
            with Path(path).open('xb') as stream: stream.write(raw)
        timed('json_write', output)
        def readback():
            assert Path(path).read_bytes() == raw
        timed('json_byte_readback', readback)
        return timed('json_file_sha256', lambda: reference(path))
    return write


@pytest.mark.parametrize('number', [1, 2], ids=['accepted_report', 'rejected_report'])
def test_two_frozen_reports_keep_exact_legacy_json_and_wire_semantics(tmp_path, monkeypatch, number):
    plan = json.loads((D/'PREPARATION.json').read_bytes())
    source = checked_path(plan['historical_reports'][number-1])
    raw = source.read_bytes()
    legacy = json.loads(raw)
    data = restore_messages(legacy['ticket'])
    payload = data['payload'][0]
    paths = [payload, payload['original_sample']]
    arrays = []
    for owner in paths:
        for key in ('color_bgr', 'depth_raw', 'object_mask'):
            values = np.asarray(owner[key])
            assert values.tolist() == owner[key]
            owner[key] = values; arrays.append(values)
    payload['target_depth_raw'] = np.asarray(payload['target_depth_raw'])
    arrays.append(payload['target_depth_raw'])
    # Dtypes are deliberately inferred fixture dtypes. The old JSON cannot
    # establish the actual runtime dtype, strides, mutability or alias graph.
    ticket_type = make_dataclass('DerivedLegacyTicket', [(name, object) for name in data], frozen=True)
    ticket = ticket_type(**data)
    prepared = SimpleNamespace(ticket=ticket)
    stored_verdict = restore_messages(legacy['result'])
    input_before = [(a.dtype.str, a.shape, a.strides, a.flags.writeable,
                     hashlib.sha256(a.tobytes()).hexdigest()) for a in arrays]
    records = {}; measurement = {}; call_order = []
    old_stages = {}; probes = {}
    for label, module in ([('old', baseline), ('candidate', candidate)] if number == 1
                          else [('candidate', candidate), ('old', baseline)]):
        value = recorder(module, tmp_path/label, legacy['source_stamp_ns'])
        def original(p, c, t):
            assert p is prepared and c is stored_verdict and t is ticket
            call_order.append(label)
            if label == 'old':
                probes['spy_before_return_wall_ns'] = time.perf_counter_ns()
                probes['spy_before_return_cpu_ns'] = time.thread_time_ns()
            return stored_verdict
        with monkeypatch.context() as context:
            if label == 'old':
                context.setattr(baseline, 'write_new', measured_legacy_writer(old_stages, probes))
            wall, cpu = time.perf_counter_ns(), time.thread_time_ns()
            returned = value.capture_observation_support(original)(prepared, stored_verdict, ticket)
            measurement[label] = dict(wall_ns=time.perf_counter_ns()-wall,
                                     thread_cpu_ns=time.thread_time_ns()-cpu)
        assert returned is stored_verdict and not value.observation_support_record_errors
        path = value.output/'observation_support_0001.json'
        records[label] = reference(path)
        if label == 'old':
            assert path.read_bytes() == raw
        else:
            timing_record = json.loads((value.output/'observation_support_0001_metrics.json').read_bytes())
            assert timing_record['record'] == records[label]
            decoded = codec.read_record(checked_path(timing_record['record']), legacy_json=True)
            assert decoded == legacy
            regenerated = (json.dumps(decoded, ensure_ascii=False, sort_keys=True,
                indent=2, allow_nan=False)+'\n').encode('utf-8')
            assert regenerated == raw
            assert timing_record['blob_occurrences'] == 7
            assert timing_record['blob_writes'] <= 5
            encoded = json.loads(path.read_bytes())['ticket']['payload'][0]
            assert encoded['object_mask'][codec.TAG]['file']['sha256'] != encoded['original_sample']['object_mask'][codec.TAG]['file']['sha256']
    assert call_order == (['old', 'candidate'] if number == 1 else ['candidate', 'old'])
    assert input_before == [(a.dtype.str, a.shape, a.strides, a.flags.writeable,
                            hashlib.sha256(a.tobytes()).hexdigest()) for a in arrays]
    measurement['old_post_fn_until_write_entry'] = dict(
        wall_ns=probes['writer_entry_wall_ns']-probes['spy_before_return_wall_ns'],
        thread_cpu_ns=probes['writer_entry_cpu_ns']-probes['spy_before_return_cpu_ns'],
        scope='direct timestamp bracket: recursive diagnostic encoding plus wrapper/lock overhead; not pure tolist or support computation')
    write_new(tmp_path/'comparison.json', dict(schema=1, historical_input=reference(source),
        records=records, measurements=measurement, old_writer_stages=old_stages,
        candidate_metrics=reference(tmp_path/'candidate/observation_support_0001_metrics.json'),
        derived_fixture=True, restored_original_typed_ticket=False,
        support_algorithm_reexecuted=False, original_function='identity-checking stored-verdict spy',
        original_verdict_reachability=legacy['result'][0]['reachable'],
        original_support_ok=legacy['result'][1]['ok'], physical_steps=0,
        wrapper_totals_include_writer_stages=True, timings_additive=False,
        exact_ndarray_tolist_time_measured=False,
        performance_result_is_component_only=True,
        paired_order='old_then_candidate' if number == 1 else 'candidate_then_old'))


@pytest.mark.parametrize('layout', ['c', 'negative', 'fortran', 'nan_endian', 'empty', 'scalar', 'overlap'])
def test_exact_array_bytes_dtype_shape_strides_and_mutability(tmp_path, layout):
    if layout == 'c': array = np.arange(18, dtype=np.uint16).reshape(3, 6)
    elif layout == 'negative': array = np.arange(48, dtype=np.int16).reshape(6, 8)[::-2, ::3]
    elif layout == 'fortran': array = np.asfortranarray(np.arange(12.).reshape(3, 4))
    elif layout == 'nan_endian':
        array = np.asarray([0x7ff8000000000007, 0x8000000000000000,
                            0x7ff0000000000000], dtype='>u8').view('>f8')
    elif layout == 'empty': array = np.empty((0, 3), dtype=np.float32)
    elif layout == 'scalar': array = np.asarray(-0., dtype=np.float32)
    else: array = np.broadcast_to(np.arange(3, dtype=np.uint8), (4, 3))
    array.setflags(write=False)
    writer = codec.Codec(tmp_path)
    value = writer.encode({'nested': (array, array)}, ticket_arrays=True)
    restored = codec.materialize(value, tmp_path)['nested']
    for got in restored:
        assert (got.dtype.str, got.shape, got.strides, got.flags.writeable) == (
            array.dtype.str, array.shape, array.strides, False)
        assert got.tobytes() == array.tobytes()
    assert writer.blob_writes == 1 and writer.blob_reuses == 1


@pytest.mark.parametrize('kind', ['sha', 'dtype', 'shape', 'stride_span', 'outside_root', 'symlink', 'mixed_marker'])
def test_corrupt_or_escaping_array_reference_is_rejected(tmp_path, kind):
    writer = codec.Codec(tmp_path)
    value = writer.encode(np.arange(8, dtype=np.float64), ticket_arrays=True)
    desc = value[codec.TAG]
    if kind == 'sha':
        path = Path(desc['file']['path']); path.write_bytes(path.read_bytes()+b'changed')
    elif kind == 'dtype': desc['dtype'] = '<i8'
    elif kind == 'shape': desc['shape'] = [4, 2]; desc['original_strides'] = [16, 8]
    elif kind == 'stride_span': desc['original_strides'] = [codec.MAX_LAYOUT_BYTES]
    elif kind == 'outside_root':
        outside = tmp_path/'other'; outside.mkdir()
        source = Path(desc['file']['path']); dest = outside/source.name; dest.write_bytes(source.read_bytes())
        desc['file'] = reference(dest)
    elif kind == 'symlink':
        path = Path(desc['file']['path']); moved = path.with_suffix('.saved'); path.rename(moved); path.symlink_to(moved)
    else: value['unexpected'] = True
    with pytest.raises((ValueError, OSError)):
        codec.materialize(value, tmp_path)


def test_legacy_schema_one_record_remains_readable(tmp_path):
    row = dict(schema=1, ticket={'id': 3}, result=[{'reachable': False}, {'ok': False}])
    path = tmp_path/'legacy.json'; write_new(path, row)
    assert codec.read_record(path, legacy_json=True) == row


def test_ros_message_bytes_and_nonfinite_result_remain_legacy_fields(tmp_path):
    from alicia_flexible_grasp_supervisor.msg import ObjectPose
    msg = ObjectPose(); msg.header.stamp.secs = 12; msg.header.stamp.nsecs = 17
    msg.header.frame_id = 'base_link'; msg.label = 'unknown'
    stream = io.BytesIO(); msg.serialize(stream)
    writer = codec.Codec(tmp_path)
    row = writer.encode({'object': msg, 'unavailable': np.float64(np.inf)}, ticket_arrays=False)
    assert bytes.fromhex(row['object']['serialized_hex']) == stream.getvalue()
    assert row['object']['ros_message_md5'] == msg._md5sum
    assert row['unavailable'] == {'nonfinite': 'inf'}


def test_original_exception_object_is_preserved_and_no_diagnostic_is_written(tmp_path):
    value = recorder(candidate, tmp_path/'candidate')
    failure = RuntimeError('original support failure')
    def original(*args): raise failure
    with pytest.raises(RuntimeError) as caught:
        value.capture_observation_support(original)(None, None, None)
    assert caught.value is failure and not list(value.output.iterdir())


@pytest.mark.parametrize('passed', [False, True])
def test_diagnostic_failure_preserves_original_return_object(tmp_path, monkeypatch, passed):
    value = recorder(candidate, tmp_path/'candidate')
    result = ({'reachable': passed}, {'ok': passed})
    def broken(*args, **kwargs): raise OSError('recording unavailable')
    monkeypatch.setattr(codec.Codec, 'write_record', broken)
    assert value.capture_observation_support(lambda *args: result)(SimpleNamespace(ticket={}), None, None) is result
    assert len(value.observation_support_record_errors) == 1
    assert value.observation_support_record_errors[0]['diagnostic_recording_complete'] is False


def test_record_limit_still_calls_original_once_and_stops_persistence(tmp_path):
    value = recorder(candidate, tmp_path/'candidate'); value.observation_support_count = 255
    calls = []; result = ({'reachable': False}, {'ok': False})
    def original(*args): calls.append(args); return result
    for _ in range(3):
        assert value.capture_observation_support(original)(SimpleNamespace(ticket={}), None, None) is result
    assert len(calls) == 3 and value.observation_support_count == 258
    assert sorted(p.name for p in value.output.iterdir()) == [
        'observation_support_0256.json', 'observation_support_0256_metrics.json']


@pytest.mark.parametrize('kind', ['object_dtype', 'reserved_tag'])
def test_unsupported_payload_is_rejected_without_unsafe_encoding(tmp_path, kind):
    value = np.asarray([object()], dtype=object) if kind == 'object_dtype' else {codec.TAG: {}}
    with pytest.raises(ValueError): codec.Codec(tmp_path).encode(value, ticket_arrays=True)


def test_record_source_stamp_is_sampled_after_original_call(tmp_path):
    value = recorder(candidate, tmp_path/'candidate', 123_000_000_017)
    result = ({'reachable': True}, {'ok': True})
    def original(*args):
        value.bus.now_ns = 123_006_000_017
        return result
    assert value.capture_observation_support(original)(SimpleNamespace(ticket={}), None, None) is result
    saved = json.loads((value.output/'observation_support_0001.json').read_bytes())
    assert saved['source_stamp_ns'] == 123_006_000_017


def test_changed_mutable_array_cannot_reuse_an_old_blob_by_object_identity(tmp_path):
    value = recorder(candidate, tmp_path/'candidate')
    array = np.arange(12, dtype=np.uint16).reshape(3, 4)
    result = ({'reachable': False}, {'ok': False})
    prepared = SimpleNamespace(ticket={'array': array})
    wrapped = value.capture_observation_support(lambda *args: result)
    assert wrapped(prepared, None, None) is result
    before = array.copy()
    array[0, 0] = 555
    assert wrapped(prepared, None, None) is result
    first = codec.read_record(value.output/'observation_support_0001.json')['ticket']['array']
    second = codec.read_record(value.output/'observation_support_0002.json')['ticket']['array']
    assert first.tobytes() == before.tobytes() and second.tobytes() == array.tobytes()
    assert len(list(value.output.glob('support_array_*.npy'))) == 2
