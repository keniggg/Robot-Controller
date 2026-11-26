"""Read-only startup proofs and bounded, descriptive owned-process CPU samples.

No affinity is changed here. Startup proof is separate from sampled coverage;
samples do not establish uninterrupted affinity or real-time acceptance.
"""
import hashlib
import json
import os
from pathlib import Path
import time

BUDGET = list(range(4, 12))
ALLOCATION = dict(physics=[4, 5], graph=[6, 7, 8, 9], prediction=[10, 11])
POLICY = 'physics2_graph4_prediction2_v1'
SOURCE_SHA = '4f41bd63c686f690d4e41457aa449a3d2b1a21d7ab10c21e09f15ba6f1b8b597'
MAX_THREADS = 256


def need(ok, message):
    if not ok:
        raise ValueError(message)


def reference(path):
    path = Path(path).resolve()
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return dict(path=str(path), sha256=h.hexdigest())


def read_ref(ref):
    need(reference(ref['path']) == ref, 'source/evidence reference changed')
    return json.loads(Path(ref['path']).read_bytes())


def mask(value):
    need(type(value) is list and value and all(type(x) is int and x >= 0 for x in value)
         and value == sorted(set(value)), 'invalid CPU mask')
    return value


def _proc_identity(path):
    stat = path.joinpath('stat').read_text().rsplit(')', 1)[1].split()
    status = dict(line.split(':', 1) for line in path.joinpath('status').read_text().splitlines() if ':' in line)
    nspid = [int(x) for x in status['NSpid'].split()]
    return dict(start_ticks=int(stat[19]), namespace_ids=nspid, namespace_id=nspid[-1],
                cpu_ticks=int(stat[11]) + int(stat[12]), state=stat[0])


def capture_process(pid, role):
    """Caller must restrict PID selection to its frozen owned unit cgroup."""
    began, cpu = time.perf_counter_ns(), time.process_time_ns()
    row = dict(pid=pid, role=role, threads=[], sampling_errors=[], transient_exits=0,
               affinity_is_descriptive=True, complete_sample=False)
    try:
        proc = Path('/proc') / str(pid)
        first = _proc_identity(proc)
        row.update(start_ticks=first['start_ticks'], namespace_pid=first['namespace_id'],
                   namespace_ids=first['namespace_ids'], net_namespace=os.readlink(proc / 'ns/net'),
                   pid_namespace=os.readlink(proc / 'ns/pid'))
        tids = sorted(int(p.name) for p in proc.joinpath('task').iterdir())
        need(0 < len(tids) <= MAX_THREADS, 'owned process thread bound exceeded')
        for tid in tids:
            task = proc / 'task' / str(tid)
            try:
                before = _proc_identity(task)
                cpus = sorted(os.sched_getaffinity(tid))
                schedstat = task.joinpath('schedstat').read_text().strip()
                after = _proc_identity(task)
                need(before['start_ticks'] == after['start_ticks']
                     and before['namespace_ids'] == after['namespace_ids'], 'thread identity changed during sample')
                row['threads'].append(dict(tid=tid, namespace_tid=before['namespace_id'],
                    start_ticks=before['start_ticks'], cpu_ticks=after['cpu_ticks'], state=after['state'],
                    schedstat=schedstat, cpus=mask(cpus)))
            except (FileNotFoundError, ProcessLookupError):
                row['transient_exits'] += 1
            except (OSError, ValueError, KeyError, IndexError) as exc:
                row['sampling_errors'].append(dict(tid=tid, error=type(exc).__name__ + ': ' + str(exc)))
        last = _proc_identity(proc)
        need(first['start_ticks'] == last['start_ticks'] and first['namespace_ids'] == last['namespace_ids'],
             'process identity changed during sample')
        row['thread_inventory_changed'] = tids != sorted(int(p.name) for p in proc.joinpath('task').iterdir())
        row['complete_sample'] = not (row['sampling_errors'] or row['transient_exits'] or row['thread_inventory_changed'])
    except (FileNotFoundError, ProcessLookupError):
        row['transient_exits'] += 1
    except (OSError, ValueError, KeyError, IndexError) as exc:
        row['sampling_errors'].append(dict(error=type(exc).__name__ + ': ' + str(exc)))
    row.update(sampling_wall_ns=time.perf_counter_ns() - began, sampling_cpu_ns=time.process_time_ns() - cpu)
    return row


def verify_startup_roles(physics, manifest_ref):
    """Strict evidence for this fixed parallel-six full-task policy selection."""
    physics = Path(physics).resolve()
    manifest = read_ref(manifest_ref)
    selected = manifest['process_affinity_record']
    policy = read_ref(selected)
    need(policy['schema'] == 1 and policy['kind'] == 'isolated_role_affinity_record'
         and policy['policy'] == POLICY and policy['cpu_budget'] == BUDGET and policy['allocation'] == ALLOCATION
         and policy['max_threads'] == MAX_THREADS and policy['max_passes'] == 3
         and policy['hardware_connected'] is False and policy['production_files_modified'] is False,
         'selected fixed CPU policy differs')
    need(manifest['canonical_source_sha256'].get(selected['path']) == selected['sha256'], 'CPU policy outside source manifest')
    need(len(policy['source_files']) == 1, 'CPU policy source count differs')
    for path, sha in policy['source_files'].items():
        need(Path(path).name == 'process_affinity.py' and sha == SOURCE_SHA
             and manifest['canonical_source_sha256'].get(path) == sha
             and reference(path)['sha256'] == sha, 'CPU executable source differs')
    cfg = json.loads((physics / 'configuration_criteria.json').read_bytes())
    need(cfg['frozen_source_manifest'] == manifest_ref, 'actual physics manifest differs')
    paths = [('physics', 'cpu_affinity.json', None),
             ('graph', 'production_graph_process/cpu_affinity.json', None),
             ('prediction', 'production_graph/twin_boundary/worker/cpu_affinity.json', None)]
    paths += [('prediction', 'production_graph/observation_search_worker/direction_%02d/cpu_affinity.json' % rank, rank)
              for rank in range(6)]
    rows = []
    for role, relative, rank in paths:
        ref = reference(physics / relative)
        receipt = read_ref(ref)
        need(receipt['role'] == role and receipt['budget'] == BUDGET and receipt['allocation'] == ALLOCATION
             and receipt['actual'] == ALLOCATION[role] and receipt['policy_record'] == selected
             and receipt['allocation_policy'] == POLICY and receipt['host_services_changed'] is False
             and receipt['isolated_role_allocation'] is True, 'actual startup role receipt differs: ' + relative)
        need(type(receipt['pid']) is int and receipt['pid'] > 0
             and set(mask(receipt['inherited'])) <= set(BUDGET), 'startup PID/inheritance invalid')
        binding = receipt['thread_binding']
        need(binding['all_existing_threads_verified'] is True and binding['process_external_affinity_changed'] is False
             and type(binding['passes']) is int and 1 <= binding['passes'] <= 3
             and binding['future_threads_and_children'] == 'kernel affinity inheritance', 'startup thread binding absent')
        threads = binding['threads']
        need(type(threads) is list and 0 < len(threads) <= MAX_THREADS, 'startup thread evidence missing')
        tids = []
        for thread in threads:
            need(type(thread['tid']) is int and thread['tid'] > 0
                 and mask(thread['actual']) == ALLOCATION[role], 'startup thread role mask differs')
            if thread['before'] is not None:
                need(set(mask(thread['before'])) <= set(BUDGET), 'startup thread escaped budget')
            tids.append(thread['tid'])
        need(len(set(tids)) == len(tids) and receipt['pid'] in tids, 'startup thread identity incomplete')
        row = dict(category=role if rank is None else 'direction_%02d' % rank, namespace_pid=receipt['pid'],
                   startup_role=role, startup_cpus=ALLOCATION[role], receipt=ref, startup_threads=len(threads),
                   expected_main_cpus=ALLOCATION[role], allowed_thread_masks=[ALLOCATION[role]], direction_rank=rank)
        if rank is not None:
            dref = reference(Path(ref['path']).with_name('direction_contract.json'))
            direction = read_ref(dref)
            need(direction['rank'] == rank and direction['budget'] == BUDGET
                 and direction['actual_cpus'] == [BUDGET[rank + 2]]
                 and direction['all_other_source_ast_nodes_identical'] is True
                 and direction['execution_authority'] is False, 'direction main-thread binding differs')
            row.update(direction_contract=dref, expected_main_cpus=direction['actual_cpus'],
                       allowed_thread_masks=[ALLOCATION[role], direction['actual_cpus']],
                       later_main_thread_override=True)
        rows.append(row)
    sensor_ref = reference(physics / 'sensor_process/runtime.json')
    sensor = read_ref(sensor_ref)
    perception_ref = reference(physics / 'production_graph/perception_process/runtime.json')
    perception = read_ref(perception_ref)
    need(sensor['cpus'] == ALLOCATION['physics'] and sensor['physical_steps'] == 0, 'sensor inherited CPU mask differs')
    need(sensor['network_namespace'] == perception['net_namespace'] and perception['hardware_connected'] is False,
         'inherited children namespace differs')
    for category, record, ref, role in [('sensor', sensor, sensor_ref, 'physics'), ('perception', perception, perception_ref, 'graph')]:
        need(type(record['pid']) is int and record['pid'] > 0, 'inherited child PID invalid')
        rows.append(dict(category=category, namespace_pid=record['pid'], startup_role=None, runtime=ref,
                         expected_main_cpus=ALLOCATION[role], allowed_thread_masks=[ALLOCATION[role]], direction_rank=None,
                         evidence='sensor actual runtime mask' if category == 'sensor' else 'unchanged graph child inheritance; runtime masks sampled separately'))
    need(len({row['namespace_pid'] for row in rows}) == len(rows), 'role PID mapping duplicated')
    return dict(passed=True, policy_record=selected, source_manifest=manifest_ref, roles=rows,
        net_namespace=sensor['network_namespace'], startup_receipts_verified=9, continuous_thread_coverage_claimed=False,
        direction_graph_overlap_cpus=[6, 7, 8, 9], direction_prediction_overlap_cpus=[10, 11],
        direction_existing_threads_may_remain_on_prediction_cpus=True, physical_steps=0, real_time_accepted=False)


def summarize_samples(samples_path, startup):
    """Describe sampled masks, race/missing coverage and startup-phase differences."""
    expected = {r['namespace_pid']: r for r in startup['roles']}
    counts = {r['category']: 0 for r in startup['roles']}
    mismatches, incomplete, errors, wall_ns, cpu_ns, total, unknown, difference_count = [], 0, 0, 0, 0, 0, 0, 0
    outside, outside_examples, within_budget_differences, full_budget_masks = 0, [], 0, 0
    different_samples = {r['category']: set() for r in startup['roles']}
    with Path(samples_path).open() as stream:
        for line in stream:
            sample = json.loads(line)
            for proc in sample['processes']:
                total += 1
                wall_ns += proc.get('sampling_wall_ns', 0)
                cpu_ns += proc.get('sampling_cpu_ns', 0)
                incomplete += int(proc.get('complete_sample') is not True)
                errors += len(proc.get('sampling_errors', []))
                for thread in proc['threads']:
                    actual = mask(thread['cpus'])
                    if not set(actual) <= set(BUDGET):
                        outside += 1
                        if len(outside_examples) < 64:
                            outside_examples.append(dict(sample=sample['index'], pid=proc['pid'], tid=thread['tid'], cpus=actual))
                role = expected.get(proc.get('namespace_pid'))
                if role is None or proc.get('net_namespace') != startup['net_namespace']:
                    unknown += 1
                    continue
                counts[role['category']] += 1
                for thread in proc['threads']:
                    actual = mask(thread['cpus'])
                    main = thread['namespace_tid'] == role['namespace_pid']
                    allowed = [role['expected_main_cpus']] if main else role['allowed_thread_masks']
                    if actual not in allowed:
                        difference_count += 1
                        in_budget = set(actual) <= set(BUDGET)
                        within_budget_differences += int(in_budget)
                        full_budget_masks += int(actual == BUDGET)
                        different_samples[role['category']].add(sample['index'])
                        if len(mismatches) < 64:
                            mismatches.append(dict(sample=sample['index'], category=role['category'], pid=proc['pid'],
                                tid=thread['tid'], cpus=actual, expected=allowed,
                                classification='within_budget_role_difference' if in_budget else 'outside_experiment_budget',
                                cause_not_inferred_from_mask=True))
    return dict(samples_reference=reference(samples_path), mode='descriptive 2s samples; separate from startup proof',
        process_observations=total, observations_per_role=counts, unsampled_roles=[k for k, n in counts.items() if not n],
        incomplete_process_samples=incomplete, sampling_errors=errors, unmapped_process_samples=unknown,
        mask_difference_count=difference_count, mask_difference_examples=mismatches, maximum_difference_examples=64,
        outside_experiment_budget_count=outside, outside_experiment_budget_examples=outside_examples,
        cpu_policy_issue_observed=outside > 0, outside_budget_count_unit='thread observations, including unmapped owned processes',
        within_budget_role_difference_count=within_budget_differences,
        full_budget_not_role_mask_count=full_budget_masks,
        repeated_role_difference_sample_counts={key: len(value) for key, value in different_samples.items() if len(value) > 1},
        role_difference_requires_review=difference_count > 0,
        role_difference_cause='not inferred; full-budget startup and later role differences are not interchangeable',
        sampling_wall_sec=wall_ns / 1e9, sampling_cpu_sec=cpu_ns / 1e9,
        baseline_observation_difference='1512 lacks per-thread affinity and observation-search processes',
        full_continuous_coverage=False, startup_acceptance_changed=False, real_time_accepted=False)
