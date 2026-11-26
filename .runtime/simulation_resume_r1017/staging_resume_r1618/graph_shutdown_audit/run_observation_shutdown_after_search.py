"""One exact archived search in the original six-direction pool, then close."""
import json
import os
from pathlib import Path
import sys
import threading
import time

from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.parallel_observation_search import ParallelObservationSearchProcess
from simulation_validation.process_affinity import apply_role
from simulation_validation.observation_search_capture import restore_arguments

D = Path(__file__).resolve().parent
prep = json.loads((D/'SEARCH_PAIR_PREPARATION.json').read_bytes())
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
manifest = json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
base = json.loads(checked_path(prep['source_manifest']).read_bytes())
extra = {r['path']: r['sha256'] for r in prep['additional_sources']}
assert not set(extra).intersection(base['canonical_source_sha256'])
assert manifest['canonical_source_sha256'] == dict(base['canonical_source_sha256'], **extra)
for row in prep['source_refs']:
    assert manifest['canonical_source_sha256'][row['path']] == row['sha256']
    checked_path(row)
assert reference(ParallelObservationSearchProcess.__init__.__code__.co_filename) == prep['pool_source']
config = json.loads(checked_path(prep['historical_graph_configuration']).read_bytes())
assert config['options']['parallel_observation_directions'] is True
assert config['options']['observation_search_process'] is True
assert config['options']['pixel_dedup_compute'] is True
assert config['config_record'] == prep['parameters']['path']
parameters = json.loads(checked_path(prep['parameters']).read_bytes())['parameters']
description = parameters['/robot_description']
assert type(description) is str and 0 < len(description) < 1024**2
apply_role('graph', out)
for row in prep['capture_input_files']:
    checked_path(row)
capture = checked_path(prep['capture'])
arguments, record = restore_arguments(capture)
assert record['source_manifest'] == prep['source_manifest']
assert record['robot_description'] == prep['capture_robot_description']
assert checked_path(record['robot_description']).read_bytes() == description.encode()
assert arguments['max_seconds'] == 5. and arguments.get('max_search_directions', 6) == 6
assert 'clock' not in arguments


def relocatable(value, root):
    """Compare all captured values with only the owning evidence path removed."""
    if isinstance(value, dict):
        if set(value) == {'path', 'sha256'}:
            path = checked_path(value)
            assert path.parent == root
            return dict(name=path.name, sha256=value['sha256'])
        return {key: relocatable(child, root) for key, child in value.items()}
    if isinstance(value, list):
        return [relocatable(child, root) for child in value]
    return value


def capture_arguments(value, root):
    return json.dumps({key: relocatable(value[key], root)
        for key in ('arguments', 'fk', 'gripper', 'robot_description')},
        sort_keys=True, separators=(',', ':'))

events = []
lock = threading.Lock()
overflow = []
wrappers = []
pool = None
failure = None
start_wall = time.perf_counter_ns()
start_cpu = time.process_time_ns()


def wrap(owner, attribute, rank, label):
    """One original bound call, same arguments/return/exception, no profiling."""
    original = getattr(owner, attribute)
    def measured(*args, **kwargs):
        wall = time.perf_counter_ns()
        cpu = time.thread_time_ns()
        error = None
        value = None
        fields = {}
        if label in ('send', 'receive') and args and type(args[0]) is dict:
            fields = {k: args[0][k] for k in ('kind', 'wire_sequence') if k in args[0]}
        if label in ('wait', 'writer_close'):
            fields['timeout'] = kwargs.get('timeout', args[0] if args else None)
        try:
            value = original(*args, **kwargs)
            return value
        except BaseException as exc:
            error = dict(type=type(exc).__name__, message=str(exc)[:2048])
            raise
        finally:
            ended_cpu = time.thread_time_ns()
            ended_wall = time.perf_counter_ns()
            row = dict(rank=rank, event=label, thread_id=threading.get_ident(),
                wall_begin_ns=wall, wall_end_ns=ended_wall, thread_cpu_ns=ended_cpu-cpu,
                fields=fields, error=error)
            if label == 'wait':
                row['returncode'] = value
            with lock:
                if len(events) < 128:
                    events.append(row)
                elif not overflow:
                    overflow.append('128-event bound exceeded; original operation unchanged')
    setattr(owner, attribute, measured)
    wrappers.append((owner, attribute, original))


try:
    pool = ParallelObservationSearchProcess(out/'pool', description, pixel_dedup=True)
    ready_wall = time.perf_counter_ns()
    assert sorted(pool.workers) == list(range(6)) and pool.counter == 0
    launches = []
    for rank, worker in sorted(pool.workers.items()):
        expected = [sys.executable, '-B', '-s', '-m', 'simulation_validation.observation_search_process',
                    str(out/'pool'/('direction_%02d' % rank)/'configuration.json')]
        assert worker.process.args == expected and worker.counter == 0 and worker.direction_rank == rank
        contract_path = out/'pool'/('direction_%02d' % rank)/'direction_contract.json'
        contract = json.loads(contract_path.read_bytes())
        assert contract['rank'] == rank and contract['budget'] == list(range(4,12))
        assert contract['actual_cpus'] == [6+rank]
        launches.append(dict(rank=rank, pid=worker.process.pid, argv=list(worker.process.args),
            direction_contract=reference(contract_path)))
        wrap(worker.responses, 'put_nowait', rank, 'receive')
        wrap(worker.writer, 'send', rank, 'send')
        wrap(worker.writer, 'close', rank, 'writer_close')
        wrap(worker.process, 'wait', rank, 'wait')
        wrap(worker.process, 'kill', rank, 'kill')
        wrap(worker, 'close', rank, 'worker_close')
    write_new(out/'ready.json', dict(case_id='original_six_directions_search_then_stop', launches=launches,
        source_manifest=prep['source_manifest'], startup_wall_ns=ready_wall-start_wall,
        searches_submitted=0, physical_steps=0, child_argv_changed=False, child_source_changed=False))
    search_error = None
    result_summary = None
    search_begin = time.perf_counter_ns()
    try:
        candidates, report = pool.search(**arguments)
        result_summary = dict(candidate_count=len(candidates), status=report['status'],
            execution_authority=report['execution_authority'],
            source_stamps_modified=report['source_stamps_modified'])
    except Exception as exc:
        search_error = dict(type=type(exc).__name__, message=str(exc))
    search_end = time.perf_counter_ns()
    close_wall = time.perf_counter_ns()
    pool.close()
    close_end = time.perf_counter_ns()
    assert pool.counter == 1
    replay_root = out/'pool/request_01'
    replay_capture = reference(replay_root/'record.json')
    replay_record = json.loads(checked_path(replay_capture).read_bytes())
    inputs_exact = capture_arguments(record, capture.parent) == capture_arguments(replay_record, replay_root)
    assert inputs_exact, 'recaptured original search arguments changed'
    receipt_path = replay_root/'parent_receipt.json'
    receipt_ref = reference(receipt_path) if receipt_path.is_file() else None
    if receipt_ref is not None:
        receipt = json.loads(checked_path(receipt_ref).read_bytes())
        assert receipt['input'] == replay_capture
        assert receipt['direction_ranks'] == list(range(6))
        assert receipt['original_total_budget_sec'] == 5.
        assert receipt['source_stamps_modified'] is False and receipt['execution_authority'] is False
    children = []
    for rank, worker in sorted(pool.workers.items()):
        root = out/'pool'/('direction_%02d' % rank)
        parent_path = root/'parent_results.json'
        child_path = root/'child_results.json'
        parent = json.loads(parent_path.read_bytes())
        child = json.loads(child_path.read_bytes())
        assert parent['requests'] in (0, 1) and child['requests'] in (0, 1)
        audit_path = out/('imports.%d.json' % worker.process.pid)
        markers = {name: dict(reference=reference(path), mtime_ns=path.stat().st_mtime_ns)
                   for name, path in [('child_result', child_path), ('parent_result', parent_path),
                                       ('import_audit', audit_path)] if path.is_file()}
        children.append(dict(rank=rank, pid=worker.process.pid, returncode=parent['returncode'],
            shutdown_error=parent['shutdown_error'], failure=parent['failure'],
            child_failure=child['failure'], reaped=worker.process.poll() is not None,
            reader_alive=worker.reader.is_alive(), writer=parent['writer'], file_markers=markers,
            parent_search_requests=parent['requests'], child_search_requests=child['requests']))
    stopped = [r['rank'] for r in events if r['event']=='receive' and r['fields'].get('kind')=='stopped']
    sends = [r for r in events if r['event']=='send' and r['fields']=={'kind':'stop'}]
    search_sends = [r['rank'] for r in events if r['event']=='send' and r['fields']=={'kind':'search'}]
    waits = [r for r in events if r['event']=='wait' and r['fields']['timeout']==6.]
    assert len(stopped) == 6 and sorted(stopped) == list(range(6))
    assert len(sends) == 6 and sorted(r['rank'] for r in sends) == list(range(6))
    assert len(search_sends) == len(set(search_sends)) and len(search_sends) <= 6
    assert len(waits) == 6 and sorted(r['rank'] for r in waits) == list(range(6))
    assert not overflow and all(r['reaped'] and not r['reader_alive'] for r in children)
    report = dict(schema=1, case_id='original_six_directions_search_then_stop', measurement_complete=True,
        source_manifest=prep['source_manifest'], launch_receipt=reference(out/'ready.json'),
        startup_wall_ns=ready_wall-start_wall, pool_close_wall_ns=close_end-close_wall,
        whole_process_wall_ns=time.perf_counter_ns()-start_wall,
        whole_process_cpu_ns=time.process_time_ns()-start_cpu,
        events=sorted(events,key=lambda x:x['wall_begin_ns']), children=children,
        all_children_clean=all(r['returncode']==0 and r['shutdown_error'] is None
                               and r['child_failure'] is None and r['failure'] is None for r in children),
        reproduced_all_six_exit_timeouts=all(r['returncode']==-9 and
            str(r['shutdown_error']).startswith('TimeoutExpired(') for r in children),
        historical_cases=prep['historical_cases'], file_mtimes_are_not_exact_stage_timings=True,
        child_main_return_or_audit_finish_profiled=False, timing_scope='parent instance wrappers only',
        paired_no_search_control=prep['idle_control_result'],
        search_wall_ns=search_end-search_begin, search_error=search_error, search_summary=result_summary,
        search_sends=sorted(search_sends), historical_input=prep['capture'], replay_capture=replay_capture,
        historical_receipt=prep['capture_receipt'], replay_parent_receipt=receipt_ref,
        recaptured_arguments_exact=inputs_exact, searches_submitted=1,
        all_six_searches_observed=(sorted(search_sends) == list(range(6))
            and all(r['parent_search_requests'] == r['child_search_requests'] == 1 for r in children)),
        search_success=search_error is None and receipt_ref is not None,
        original_total_search_deadline_sec=5., source_stamps_modified=False,
        algorithms_reexecuted=True,
        original_child_wait_sec=6., graph_close_15s_executed=False, automatic_retry=False,
        physical_steps=0, hardware_connected=False, full_task_acceptance=False)
    write_new(out/'measurement.json',report)
except BaseException as exc:
    failure = dict(type=type(exc).__name__, message=str(exc))
    raise
finally:
    # Same original owner closes only if first close was never reached.
    if pool is not None and not pool.closed:
        pool.close()
    for owner, attribute, original in reversed(wrappers):
        setattr(owner, attribute, original)
    if failure is not None:
        write_new(out/'failure.json',dict(failure=failure,events=events,overflow=overflow,
            physical_steps=0,automatic_retry=False))
