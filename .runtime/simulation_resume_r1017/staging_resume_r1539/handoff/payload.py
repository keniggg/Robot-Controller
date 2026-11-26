"""Finite real-pipe transport microbenchmark, never graph/physics execution."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import signal
import statistics
import struct
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from buffered_response import BufferedResponseReader
from simulation_validation.direct_graph_pipe import DirectWriter, receive
from simulation_validation.node_pipe import read_frame, MAX_HEADER, MAX_PAYLOAD

STEPS = 500
NEGATIVE_IDS = ['coalesced_frames', 'fragmented_frame', 'binary_payload_exact',
    'partial_prefix_eof', 'partial_header_eof', 'partial_payload_eof', 'bad_json',
    'zero_header', 'oversize_header', 'negative_payload', 'bool_payload',
    'oversize_payload', 'empty_timeout', 'expired_prefetch', 'bad_sequence',
    'bad_index', 'bad_operation', 'unexpected_response_payload']
ORDER = ['current', 'buffered', 'buffered', 'current'] * 2
MEASUREMENT_IDS = [condition + '_' + str(i + 1) + '_' + method
    for condition in ('uncontended', 'fixed_contention')
    for i, method in enumerate(ORDER[:4])]
CASE_IDS = NEGATIVE_IDS + MEASUREMENT_IDS


def require(value, message):
    if not value:
        raise ValueError(message)


def reference(path):
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def frame(header, payload=b''):
    raw = json.dumps(header, allow_nan=False, separators=(',', ':')).encode()
    return struct.pack('!I', len(raw)) + raw + payload


def receiver(method, fd):
    if method == 'current':
        return lambda deadline: receive(fd, deadline), None
    reader = BufferedResponseReader(fd)
    return reader.receive, reader


def validate_response(row, payload, operation, index):
    require(not payload and row['wire_sequence'] == index, 'response payload/sequence mismatch')
    require(row.get('index') == index and row.get('operation') == operation, 'response operation/index mismatch')


def negative_case(name, method):
    base = dict(operation='commit_written', index=1, wire_sequence=1, payload_size=0)
    raw = frame(base)
    expected = None
    payload = b''
    if name == 'coalesced_frames' or name == 'expired_prefetch':
        raw += frame(dict(base, index=2, wire_sequence=2))
    elif name == 'binary_payload_exact':
        payload = bytes(range(256)) * 2
        raw = frame(dict(base, payload_size=len(payload)), payload)
    elif name == 'partial_prefix_eof':
        raw, expected = raw[:2], EOFError
    elif name == 'partial_header_eof':
        raw, expected = raw[:7], EOFError
    elif name == 'partial_payload_eof':
        raw, expected = frame(dict(base, payload_size=5), b'xx'), EOFError
    elif name == 'bad_json':
        raw, expected = struct.pack('!I', 2) + b'{]', ValueError
    elif name == 'zero_header':
        raw, expected = struct.pack('!I', 0), ValueError
    elif name == 'oversize_header':
        raw, expected = struct.pack('!I', MAX_HEADER + 1), ValueError
    elif name in ('negative_payload', 'bool_payload', 'oversize_payload'):
        value = {'negative_payload': -1, 'bool_payload': True, 'oversize_payload': MAX_PAYLOAD + 1}[name]
        raw, expected = frame(dict(base, payload_size=value)), ValueError
    elif name == 'empty_timeout':
        raw, expected = b'', TimeoutError
    elif name == 'bad_sequence':
        raw, expected = frame(dict(base, wire_sequence=2)), ValueError
    elif name == 'bad_index':
        raw, expected = frame(dict(base, index=2)), ValueError
    elif name == 'bad_operation':
        raw, expected = frame(dict(base, operation='update')), ValueError
    elif name == 'unexpected_response_payload':
        raw, expected = frame(dict(base, payload_size=1), b'x'), ValueError
    read_fd, write_fd = os.pipe()
    os.set_blocking(read_fd, False)
    take, reader = receiver(method, read_fd)
    writer = None
    closed = False
    try:
        if name == 'fragmented_frame':
            def fragments():
                try:
                    for start in range(0, len(raw), 3):
                        os.write(write_fd, raw[start:start+3])
                        time.sleep(.0002)
                finally:
                    os.close(write_fd)
            writer = threading.Thread(target=fragments)
            writer.start()
            closed = True
        elif raw:
            os.write(write_fd, raw)
            os.close(write_fd)
            closed = True
        try:
            row, body = take(time.monotonic() + (.01 if name == 'empty_timeout' else 1.))
            if expected is not None:
                if name in ('bad_sequence', 'bad_index', 'bad_operation', 'unexpected_response_payload'):
                    validate_response(row, body, 'commit_written', 1)
                raise AssertionError('invalid frame accepted: ' + name)
            if name == 'coalesced_frames':
                require(row == base and body == b'', 'first coalesced frame differs')
                second, body = take(time.monotonic() + 1.)
                require(second == dict(base, index=2, wire_sequence=2) and not body, 'second frame differs')
            elif name == 'expired_prefetch':
                if reader is not None:
                    require(reader.retained_bytes > 0, 'prefetch control not exercised')
                try:
                    take(time.monotonic() - .01)
                except TimeoutError:
                    return dict(passed=True, expected='expired absolute deadline rejected')
                raise ValueError('expired prefetched frame accepted')
            elif name == 'binary_payload_exact':
                require(row == dict(base, payload_size=len(payload)) and body == payload, 'binary bytes differ')
            else:
                validate_response(row, body, 'commit_written', 1)
                require(row == base, 'header changed')
            return dict(passed=True, expected='unchanged frame accepted')
        except (EOFError, ValueError, TimeoutError) as exc:
            if expected is not None and isinstance(exc, expected):
                return dict(passed=True, expected=expected.__name__, actual=type(exc).__name__)
            raise
    finally:
        if not closed:
            os.close(write_fd)
        if writer is not None:
            writer.join(1.)
            require(not writer.is_alive(), 'fragment writer did not stop')
        os.close(read_fd)


def frozen_messages(fixture):
    requests, replies = [], []
    hashes = [hashlib.sha256(), hashlib.sha256()]
    sizes = [0, 0]
    for step in range(STEPS):
        for phase, template in enumerate(fixture['requests']):
            index = step * 3 + phase + 1
            req = dict(template, index=index)
            reply = dict(operation=req['operation'], index=index, value=fixture['response_values'][phase],
                snapshot=fixture['snapshot'], error=None)
            requests.append(req)
            replies.append(reply)
            for j, header in enumerate((req, reply)):
                wire = frame(dict(header, payload_size=0, wire_sequence=index))
                hashes[j].update(wire)
                sizes[j] += len(wire)
    require(sum(sizes) < 4 * 1024 * 1024, 'generated wire input exceeds fixed bound')
    return requests, replies, dict(request_sha256=hashes[0].hexdigest(), response_sha256=hashes[1].hexdigest(),
        request_bytes=sizes[0], response_bytes=sizes[1], digest_scope='deterministically generated wire bytes, not historical wire capture')


def workload(template, evidence):
    # Artificial secondary pressure, not a reproduction of graph callbacks/GIL.
    began = time.thread_time()
    for i in range(4096):
        json.loads(json.dumps(template, allow_nan=False, separators=(',', ':')))
        if i % 64 == 63:
            evidence.update(iterations_completed=i + 1, cpu_sec_so_far=time.thread_time() - began)
        if i % 32 == 31:
            time.sleep(.0005)
    evidence.update(iterations=4096, thread_cpu_sec=time.thread_time() - began,
        kind='artificial bounded JSON workload in peer interpreter')


def alarm(signum, stack):
    raise TimeoutError('finite benchmark wall watchdog')


def measure(case_id, method, condition, fixture, requests, replies, wire_identity):
    request_read, request_write = os.pipe()
    response_read, response_write = os.pipe()
    status_read, status_write = os.pipe()
    pid = os.fork()
    if pid == 0:
        try:
            os.close(request_write); os.close(response_read); os.close(status_read)
            os.sched_setaffinity(0, {7})
            sys.setswitchinterval(.001)
            signal.signal(signal.SIGALRM, alarm); signal.alarm(10)
            evidence = {}
            pressure = None
            with os.fdopen(request_read, 'rb') as incoming, os.fdopen(response_write, 'wb', buffering=0) as outgoing:
                writer = DirectWriter(outgoing)
                if condition == 'fixed_contention':
                    pressure = threading.Thread(target=workload, args=(fixture['requests'][2], evidence))
                    pressure.start()
                os.write(status_write, b'R')
                applied = False
                for index, (expected, reply) in enumerate(zip(requests, replies), 1):
                    row, body = read_frame(incoming)
                    require(row == dict(expected, payload_size=0, wire_sequence=index) and not body, 'peer request bytes/sequence differ')
                    phase = (index - 1) % 3
                    if phase == 0:
                        require(not applied, 'next before preceding update')
                    elif phase == 1:
                        require(row['actual_targets'] == fixture['response_values'][0], 'fixture commit differs from issued control')
                        applied = True
                    else:
                        require(applied, 'update before fixture commit acknowledgement')
                        applied = False
                    writer.send(reply)
                pressure_at_rpc_end = dict(alive=pressure.is_alive() if pressure else False,
                    sampled_iterations=evidence.get('iterations_completed', 0),
                    sampled_thread_cpu_sec=evidence.get('cpu_sec_so_far', 0.),
                    sampling_granularity_iterations=64)
                if pressure is not None:
                    pressure.join(3.)
                    require(not pressure.is_alive() and evidence.get('iterations') == 4096, 'bounded pressure incomplete')
                evidence.update(ack_count=writer.sent, request_count=len(requests), real_physical_commits=0,
                    switch_interval_sec=sys.getswitchinterval(), pressure_at_rpc_end=pressure_at_rpc_end,
                    pressure_join_excluded_from_rpc_timing=True, uniform_contention_claimed=False)
                os.write(status_write, json.dumps(evidence).encode())
            os.close(status_write)
            os._exit(0)
        except BaseException as exc:
            detail = 'benchmark peer: ' + type(exc).__name__ + ': ' + str(exc)
            os.write(2, (detail[:1500] + '\n').encode('utf-8', errors='replace'))
            os._exit(70)
    os.close(request_read); os.close(response_write); os.close(status_write)
    os.set_blocking(response_read, False)
    take, reader = receiver(method, response_read)
    old_affinity = os.sched_getaffinity(0)
    os.sched_setaffinity(0, {6})
    waited = False
    try:
        require(os.read(status_read, 1) == b'R', 'peer readiness missing')
        latencies = []
        with os.fdopen(request_write, 'wb', buffering=0) as outgoing:
            writer = DirectWriter(outgoing)
            wall, cpu = time.perf_counter(), time.thread_time()
            for index, (request, expected) in enumerate(zip(requests, replies), 1):
                entered = time.perf_counter()
                deadline = time.monotonic() + 3.
                writer.send(request, deadline=deadline)
                row, body = take(deadline)
                validate_response(row, body, request['operation'], index)
                require(row == dict(expected, payload_size=0, wire_sequence=index), 'reply fields differ')
                latencies.append(time.perf_counter() - entered)
            wall, cpu = time.perf_counter() - wall, time.thread_time() - cpu
        peer = b''
        while True:
            part = os.read(status_read, 4096)
            if not part:
                break
            peer += part
            require(len(peer) < 4096, 'peer report size exceeded')
        _, status = os.waitpid(pid, 0); waited = True
        require(os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0, 'peer failed')
        peer = json.loads(peer)
        require(peer['ack_count'] == peer['request_count'] == STEPS * 3, 'missing request/ACK')
        return dict(id=case_id, method=method, condition=condition, passed=True,
            wall_sec=wall, thread_cpu_sec=cpu, steps=STEPS, requests=STEPS*3, acknowledgements=STEPS*3,
            median_rpc_sec=statistics.median(latencies), p95_rpc_sec=sorted(latencies)[math.ceil(.95*len(latencies))-1],
            max_rpc_sec=max(latencies), wire_identity=wire_identity, peer=peer,
            peer_is_independent_process=True, parent_cpu=6, peer_cpu=7,
            parent_switch_interval_sec=sys.getswitchinterval(),
            candidate_successful_read_calls=reader.successful_read_calls if reader else None,
            candidate_max_retained_bytes=reader.max_retained if reader else None,
            current_minimum_successful_response_reads_from_source=2*STEPS*3 if method == 'current' else None,
            small_zero_payload_response_scope=True, bulk_ROS_or_RGBD_performance_measured=False)
    finally:
        os.sched_setaffinity(0, old_affinity)
        os.close(response_read); os.close(status_read)
        if not waited:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            os.waitpid(pid, 0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--phase', choices=('collect', 'execute'), required=True)
    parser.add_argument('--plan', type=Path, required=True)
    args = parser.parse_args()
    require(os.environ.get('INTEGRATED_SANDBOX') == '1', 'kernel isolation required')
    resource.setrlimit(resource.RLIMIT_FSIZE, (8*1024*1024, 8*1024*1024))
    signal.signal(signal.SIGALRM, alarm); signal.alarm(60)
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    plan = json.loads(args.plan.read_bytes())
    preparation_ref = plan['preparation']
    require(reference(Path(preparation_ref['path'])) == preparation_ref, 'preparation changed')
    prep = json.loads(Path(preparation_ref['path']).read_bytes())
    require(prep['specification']['case_ids'] == CASE_IDS, 'case inventory differs')
    for ref in prep['sources'] + prep['fixtures']:
        require(reference(Path(ref['path'])) == ref, 'source/fixture changed')
    fixture = json.loads(Path(prep['fixtures'][0]['path']).read_bytes())
    requests, replies, identity = frozen_messages(fixture)
    if args.phase == 'collect':
        result = dict(phase='collect', case_ids=CASE_IDS, negative_case_ids=NEGATIVE_IDS,
            measurement_case_ids=MEASUREMENT_IDS, timings_executed=False, physical_steps=0,
            wire_identity=identity, specification=prep['specification'])
        filename = 'inventory.json'
    else:
        controls = []
        measurements = []
        result = dict(phase='execute', all_passed=False, case_ids=CASE_IDS, negative_controls=controls,
            measurements=measurements, physical_steps=0, hardware_connected=False,
            input_kind='reconstructed_transport_fixture', original_algorithms_executed=False,
            synthetic_fixture_commit_is_not_physical_commit=True, GIL_cause_proved=False,
            real_task_speedup_claimed=False, all_passed_scope='protocol/coverage only; performance decision separate',
            zero_payload_final_deadline_recheck_added=False, fixture=prep['fixtures'][0], wire_identity=identity)
        filename = 'results.json'
        current_case = None
        try:
            for name in NEGATIVE_IDS:
                current_case = name
                outcomes = {method:negative_case(name, method) for method in ('current', 'buffered')}
                controls.append(dict(id=name, passed=all(v['passed'] for v in outcomes.values()), methods=outcomes))
            for number, (case_id, method) in enumerate(zip(MEASUREMENT_IDS, ORDER)):
                current_case = case_id
                condition = 'uncontended' if number < 4 else 'fixed_contention'
                measurements.append(measure(case_id, method, condition, fixture, requests, replies, identity))
            result['all_passed'] = True
        except BaseException as exc:
            completed = {row['id'] for row in controls + measurements}
            result.update(failure=type(exc).__name__ + ': ' + str(exc), failed_case=current_case,
                unfinished_case_ids=[name for name in CASE_IDS if name not in completed], automatic_retry=False)
            with (output / filename).open('x') as stream:
                json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
                stream.write('\n')
            raise
    with (output / filename).open('x') as stream:
        json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')
    print(json.dumps(dict(output=str(output / filename), phase=args.phase, physical_steps=0)))


if __name__ == '__main__':
    main()
