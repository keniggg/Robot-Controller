"""One forensic original six-direction ready/stop run; never submits search."""
import json
import os
from pathlib import Path
import sys
import threading
import time

from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.parallel_observation_search import ParallelObservationSearchProcess
from simulation_validation.process_affinity import apply_role

D = Path(__file__).parent
prep = json.loads((D/'READY_STOP_PREPARATION.json').read_bytes())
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
    write_new(out/'ready.json', dict(case_id='original_six_directions_ready_stop', launches=launches,
        source_manifest=prep['source_manifest'], startup_wall_ns=ready_wall-start_wall,
        searches_submitted=0, physical_steps=0, child_argv_changed=False, child_source_changed=False))
    close_wall = time.perf_counter_ns()
    pool.close()
    close_end = time.perf_counter_ns()
    assert pool.counter == 0 and all(w.counter == 0 for w in pool.workers.values())
    children = []
    for rank, worker in sorted(pool.workers.items()):
        root = out/'pool'/('direction_%02d' % rank)
        parent_path = root/'parent_results.json'
        child_path = root/'child_results.json'
        parent = json.loads(parent_path.read_bytes())
        child = json.loads(child_path.read_bytes())
        assert parent['requests'] == child['requests'] == 0
        audit_path = out/('imports.%d.json' % worker.process.pid)
        markers = {name: dict(reference=reference(path), mtime_ns=path.stat().st_mtime_ns)
                   for name, path in [('child_result', child_path), ('parent_result', parent_path),
                                       ('import_audit', audit_path)] if path.is_file()}
        children.append(dict(rank=rank, pid=worker.process.pid, returncode=parent['returncode'],
            shutdown_error=parent['shutdown_error'], failure=parent['failure'],
            child_failure=child['failure'], reaped=worker.process.poll() is not None,
            reader_alive=worker.reader.is_alive(), writer=parent['writer'], file_markers=markers,
            search_requests=0))
    stopped = [r['rank'] for r in events if r['event']=='receive' and r['fields'].get('kind')=='stopped']
    sends = [r for r in events if r['event']=='send']
    waits = [r for r in events if r['event']=='wait' and r['fields']['timeout']==6.]
    assert len(stopped) == 6 and sorted(stopped) == list(range(6))
    assert len(sends) == 6 and all(r['fields']=={'kind':'stop'} for r in sends)
    assert len(waits) == 6 and sorted(r['rank'] for r in waits) == list(range(6))
    assert not overflow and all(r['reaped'] and not r['reader_alive'] for r in children)
    report = dict(schema=1, case_id='original_six_directions_ready_stop', measurement_complete=True,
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
        startup_and_stop_only=True, searches_submitted=0, algorithms_reexecuted=False,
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
