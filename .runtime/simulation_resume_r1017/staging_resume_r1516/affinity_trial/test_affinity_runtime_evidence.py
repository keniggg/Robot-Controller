"""Five finite startup-proof cases; constructed records are not actual CPU use."""
import copy
import json
from pathlib import Path

import pytest

import affinity_runtime_evidence_r1532 as proof


@pytest.fixture
def constructed(tmp_path):
    source = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/simulation_validation/process_affinity.py')
    assert proof.reference(source)['sha256'] == proof.SOURCE_SHA

    def write(path, value):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value) + '\n')
        return proof.reference(path)

    selected = write(tmp_path / 'selected.json', dict(schema=1, kind='isolated_role_affinity_record',
        policy=proof.POLICY, cpu_budget=proof.BUDGET, allocation=proof.ALLOCATION,
        max_threads=256, max_passes=3, hardware_connected=False, production_files_modified=False,
        source_files={str(source): proof.SOURCE_SHA}))
    manifest = write(tmp_path / 'manifest.json', dict(process_affinity_record=selected,
        canonical_source_sha256={str(source): proof.SOURCE_SHA, selected['path']: selected['sha256']}))
    physics = tmp_path / 'physics'
    write(physics / 'configuration_criteria.json', dict(frozen_source_manifest=manifest))
    rows = [('physics', 'cpu_affinity.json', None),
        ('graph', 'production_graph_process/cpu_affinity.json', None),
        ('prediction', 'production_graph/twin_boundary/worker/cpu_affinity.json', None)]
    rows += [('prediction', 'production_graph/observation_search_worker/direction_%02d/cpu_affinity.json' % rank, rank)
             for rank in range(6)]
    for pid, (role, relative, rank) in enumerate(rows, 10):
        cpus = proof.ALLOCATION[role]
        write(physics / relative, dict(role=role, budget=proof.BUDGET, allocation=proof.ALLOCATION,
            actual=cpus, policy_record=selected, allocation_policy=proof.POLICY, host_services_changed=False,
            isolated_role_allocation=True, pid=pid, inherited=proof.BUDGET,
            thread_binding=dict(all_existing_threads_verified=True, process_external_affinity_changed=False,
                passes=1, future_threads_and_children='kernel affinity inheritance',
                threads=[dict(tid=pid, before=proof.BUDGET, actual=cpus)])))
        if rank is not None:
            write((physics / relative).with_name('direction_contract.json'), dict(rank=rank, budget=proof.BUDGET,
                actual_cpus=[proof.BUDGET[rank + 2]], all_other_source_ast_nodes_identical=True, execution_authority=False))
    write(physics / 'sensor_process/runtime.json', dict(pid=30, cpus=[4, 5], physical_steps=0, network_namespace='constructed-private-net'))
    write(physics / 'production_graph/perception_process/runtime.json', dict(pid=31, net_namespace='constructed-private-net', hardware_connected=False))
    return physics, manifest, write


def test_constructed_startup_receipts_and_direction_override(constructed):
    physics, manifest, _ = constructed
    result = proof.verify_startup_roles(physics, manifest)
    assert result['passed'] and result['startup_receipts_verified'] == 9
    direction = next(r for r in result['roles'] if r['category'] == 'direction_00')
    assert direction['startup_cpus'] == [10, 11] and direction['expected_main_cpus'] == [6]
    assert direction['allowed_thread_masks'] == [[10, 11], [6]]
    assert result['continuous_thread_coverage_claimed'] is False


@pytest.mark.parametrize('case,error', [
    ('missing_receipt', FileNotFoundError),
    ('foreign_thread_mask', ValueError),
    ('missing_thread_record', KeyError),
    ('unbound_policy_reference', ValueError),
])
def test_startup_record_and_mask_rejections(constructed, case, error):
    physics, manifest, write = constructed
    path = physics / 'cpu_affinity.json'
    record = json.loads(path.read_bytes())
    if case == 'missing_receipt':
        path.unlink()
    else:
        if case == 'foreign_thread_mask':
            record['thread_binding']['threads'][0]['actual'] = [3, 4]
        elif case == 'missing_thread_record':
            del record['thread_binding']['threads']
        elif case == 'unbound_policy_reference':
            record['policy_record'] = copy.deepcopy(record['policy_record'])
            record['policy_record']['sha256'] = '0' * 64
        write(path, record)
    with pytest.raises(error):
        proof.verify_startup_roles(physics, manifest)
