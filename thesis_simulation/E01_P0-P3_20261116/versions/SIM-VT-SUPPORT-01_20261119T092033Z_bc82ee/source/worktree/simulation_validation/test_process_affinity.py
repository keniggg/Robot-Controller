import pytest
from simulation_validation.process_affinity import allocation


def test_partition_uses_exact_eight_budget_without_host_control_cpus():
    roles=allocation(list(range(4,12)))
    assert roles==dict(physics=[4,5,6,7],graph=[8,9],prediction=[10,11])
    assert sorted(c for subset in roles.values() for c in subset)==list(range(4,12))
    assert allocation([4,6])==dict(physics=[4,6],graph=[4,6],prediction=[4,6])


@pytest.mark.parametrize('cpus',[[],[4,4],list(range(9)),[-1,2],[1.,2]])
def test_invalid_budgets_are_rejected(cpus):
    with pytest.raises(ValueError):allocation(cpus)


def test_role_can_use_own_reserved_cores_after_narrow_inheritance(tmp_path):
    import os,json
    from simulation_validation.process_affinity import apply_role
    budget=json.loads(os.environ['SIMULATION_EXPERIMENT_CPU_BUDGET'])
    if len(budget)!=8:pytest.skip('requires explicit eight-core isolated test allocation')
    before=os.sched_getaffinity(0)
    try:
        os.sched_setaffinity(0,allocation(budget)['graph'])
        apply_role('prediction',tmp_path)
        assert sorted(os.sched_getaffinity(0))==allocation(budget)['prediction']
        receipt=json.loads((tmp_path/'cpu_affinity.json').read_text())
        assert receipt['actual']==allocation(budget)['prediction']
    finally:os.sched_setaffinity(0,before)
