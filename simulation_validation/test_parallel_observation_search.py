import copy
import inspect
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
import threading

import pytest

from simulation_validation import parallel_observation_search as parallel


def selector(unique,max_search_directions=6):
    directions = unique[:max_search_directions]
    return directions


def changed_selector(unique,max_search_directions=6):
    directions = unique[:3]
    return directions


@pytest.mark.parametrize('rank',range(6))
def test_disjoint_selection_keeps_original_coverage_cap_and_empty_direction(rank):
    function=parallel.direction_function(selector,rank)
    assert function(list(range(8)))==[rank]
    assert function([0,1],max_search_directions=2)==([rank] if rank<2 else [])
    assert inspect.signature(function)==inspect.signature(selector)


@pytest.mark.parametrize('rank',[-1,6,True,1.5,None])
def test_invalid_rank_never_builds_a_search(rank):
    with pytest.raises(ValueError):parallel.direction_function(selector,rank)


def test_changed_source_selector_is_not_silently_accepted():
    with pytest.raises(ValueError,match='selector changed'):
        parallel.direction_function(changed_selector,0)


def test_actual_original_helpers_and_defaults_survive_direction_compilation():
    from simulation_validation.pixel_dedup_compute import observation_search
    original=observation_search()
    for rank in range(6):
        function=parallel.direction_function(original,rank)
        assert inspect.signature(function)==inspect.signature(original)
        for key in ['_backend','observation_endpoint_support_bound',
                'validate_planned_observation_working_volume','validate_arrival_projection',
                'observation_endpoint_joint_reserve','missing_side_view_gain',
                'validate_observation_support_projection']:
            assert function.__globals__[key] is original.__globals__[key]


def test_cpu_budget_leaves_two_experiment_cpus_and_uses_six_distinct_cpus():
    assert [parallel.direction_cpu(list(range(4,12)),i) for i in range(6)]==list(range(6,12))


@pytest.mark.parametrize('budget',[[4,5],list(range(9)),[4]*8,[True,5,6,7,8,9,10,11]])
def test_incomplete_duplicate_or_unbounded_cpu_budget_rejected(budget):
    with pytest.raises(ValueError):parallel.direction_cpu(budget,0)


def arguments():
    return dict(source=dict(binding=dict(snapshot_stamp_ns=123,target_epoch=2)),
        fk=SimpleNamespace(names=['j'],model_sha256='model'),gripper=None,
        current_joint_positions=[0.],opening_width_m=.04,gaps=[],
        depth_uncertainty_m=.003,joint_error_bounds_rad=[.01])


def candidate(rank,cost):
    return dict(binding=dict(snapshot_stamp_ns=123,target_epoch=2),
        model_sha256='model',joint_names=['j'],q=[.1],joint_max_delta_rad=cost,
        direction_gap_index=rank,execution_authority=False,endpoint_checks={'sentinel':rank})


def results():
    return {i:([candidate(i,6-i)],dict(status='complete',selected_direction_count=1,
        policy='original',directions=[dict(gap_index=i,side_sign=1,accepted=True)])) for i in range(6)}


def test_merge_keeps_first_original_ranked_families_then_original_cost_order():
    values=results();proposals,audit=parallel.merge_results(values,arguments())
    assert [c['direction_gap_index'] for c in proposals]==[1,0]
    assert proposals[0] is values[1][0][0]
    assert proposals[0]['endpoint_checks']=={'sentinel':1}
    assert audit['candidate_count']==2 and audit['qualified_direction_count']==2
    assert len(audit['directions'])==6 and audit['original_gate_changes'] is False


@pytest.mark.parametrize('change',['binding','model','names','nonfinite','authority','too_many','multiple_directions','foreign_rank'])
def test_corrupt_or_foreign_direction_result_never_becomes_a_proposal(change):
    values=results();row=values[0][0][0]
    if change=='binding':row['binding']['snapshot_stamp_ns']=124
    elif change=='model':row['model_sha256']='other'
    elif change=='names':row['joint_names']=['other']
    elif change=='nonfinite':row['q']=[float('nan')]
    elif change=='authority':row['execution_authority']=True
    elif change=='too_many':values[0]=(values[0][0]*3,values[0][1])
    elif change=='multiple_directions':values[0][1]['selected_direction_count']=2
    else:values[6]=values.pop(5)
    with pytest.raises(ValueError):parallel.merge_results(values,arguments())


def test_original_invalid_input_status_and_zero_candidates_are_retained():
    values={i:([],dict(status='invalid_input',directions=[])) for i in range(6)}
    proposals,audit=parallel.merge_results(values,arguments())
    assert proposals==() and audit['status']=='invalid_input'


def pool(tmp_path):
    value=object.__new__(parallel.ParallelObservationSearchProcess)
    value.output=tmp_path/'pool';value.output.mkdir()
    value.model='unused';value.function=selector
    value.counter=0;value.closed=False;value.failure=None;value.lock=threading.Lock()
    value.executor=ThreadPoolExecutor(max_workers=6)
    return value


def test_all_workers_receive_one_capture_identity_and_one_parent_deadline(tmp_path,monkeypatch):
    value=pool(tmp_path);seen=[];captures=[]
    capture={'path':'one-record','sha256':'one-hash'}
    def save(*args,**kwargs):captures.append(args);return capture
    monkeypatch.setattr(parallel,'write_capture',save)
    class Worker:
        def search_captured(self,record,maximum,deadline):
            seen.append((record,maximum,deadline))
            return (),dict(status='invalid_input',directions=[])
    value.workers={i:Worker() for i in range(6)}
    try:
        proposals,audit=value.search(**arguments())
        assert proposals==() and len(captures)==1 and len(seen)==6
        assert all(record is capture and maximum==5. for record,maximum,_ in seen)
        assert len({deadline for _,_,deadline in seen})==1
    finally:value.executor.shutdown(wait=True)


def test_capture_cost_consumes_shared_budget_and_prevents_dispatch(tmp_path,monkeypatch):
    value=pool(tmp_path);now=[0.]
    monkeypatch.setattr(parallel.time,'monotonic',lambda:now[0])
    def expensive(*args,**kwargs):now[0]=5.;return {'path':'record','sha256':'hash'}
    monkeypatch.setattr(parallel,'write_capture',expensive)
    value.workers={}
    try:
        with pytest.raises(TimeoutError):value.search(**arguments())
        assert value.failure
    finally:value.executor.shutdown(wait=True)


def test_pool_cannot_be_created_outside_isolation(tmp_path,monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX',raising=False)
    with pytest.raises(RuntimeError):parallel.ParallelObservationSearchProcess(tmp_path/'never','unused')
    assert not (tmp_path/'never').exists()
