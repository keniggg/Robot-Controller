"""Explicit Mock cleanup fixtures; no physical or complete-task success claim."""
from copy import deepcopy
import json
from types import SimpleNamespace

import pytest

from . import worker_finalization
from .worker_finalization import finalize_components


class MockCamera:
    def __init__(self, error=None, returned=None):
        self.error=error;self.returned=returned;self.close_called=False

    def close(self):
        self.close_called=True
        if self.error is not None:raise self.error
        return self.returned


class MockGraph:
    def __init__(self, error=None, returned=None, failure=None):
        self.error=error;self.returned=returned;self.failure=failure
        self.start_response=dict(success=False,message='constructed original task rejection')
        self.close_called=False;self.closed=False

    def close(self):
        self.close_called=True
        if self.error is not None:raise self.error
        self.closed=True
        return self.returned


def result():
    return dict(run_id='mock-finalization-only', termination='PRIMARY_WORLD_REJECTION',
        total_physical_steps=7, physics_wall_sec=.123, success=None,
        rounds=[dict(termination='PRIMARY_WORLD_REJECTION',
                     metrics=dict(physical_steps=7,simulated_sec=.014),
                     closure_component_verified=False)])


def child(output):
    directory=output/'production_graph';directory.mkdir()
    (directory/'results.json').write_text(json.dumps(dict(fixture='explicit Mock graph summary')))


def assert_world_unchanged(after,before):
    for name in ['run_id','termination','total_physical_steps','physics_wall_sec','rounds',
                 'success','full_task_passed','full_task_success','simulation_phase_success']:
        if name in before:assert after[name]==before[name]


def test_successful_cleanup_collects_existing_mock_summary_without_new_success(tmp_path):
    child(tmp_path);camera=MockCamera();graph=MockGraph();record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,camera,graph)==0
    assert camera.close_called and graph.closed
    assert record['finalization_complete'] and not record['finalization_failures']
    assert record['original_task_result']==graph.start_response
    assert record['production_graph']['path']==str(tmp_path/'production_graph/results.json')
    assert record['success'] is None
    assert_world_unchanged(record,before)


def test_camera_failure_still_closes_graph_and_preserves_primary_world_result(tmp_path):
    child(tmp_path);camera=MockCamera(RuntimeError('constructed fsync failure'));graph=MockGraph()
    record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,camera,graph)>=2
    assert camera.close_called and graph.closed
    assert record['finalization_failures'][0]['stage']=='camera.close'
    assert record['finalization_failures'][0]['message']=='constructed fsync failure'
    assert record['production_graph'] and record['original_task_result']==graph.start_response
    assert not record['finalization_complete'] and record['success'] is None
    assert record['aggregate_acceptance_passed'] is False
    assert_world_unchanged(record,before)


def test_graph_close_failure_is_independent_of_existing_child_summary(tmp_path):
    child(tmp_path);camera=MockCamera();graph=MockGraph(RuntimeError('constructed graph close failure'))
    record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,camera,graph)>=2
    assert camera.close_called and graph.close_called and not graph.closed
    assert [x['stage'] for x in record['finalization_failures']]==['graph.close']
    assert record['production_graph'] is not None
    assert record['original_task_result']==graph.start_response
    assert_world_unchanged(record,before)


def test_both_cleanup_exceptions_prevent_aggregate_acceptance_without_erasing_physical_outcome(tmp_path):
    child(tmp_path);camera=MockCamera(OSError('constructed camera error'))
    graph=MockGraph(ValueError('constructed graph error'));record=result()
    record.update(success=True,full_task_passed=True,simulation_phase_success=True)
    before=deepcopy(record)
    assert finalize_components(record,tmp_path,camera,graph)>=2
    assert camera.close_called and graph.close_called
    assert [x['stage'] for x in record['finalization_failures']]==['camera.close','graph.close']
    assert record['success'] is record['full_task_passed'] is record['simulation_phase_success'] is True
    assert record['aggregate_acceptance_passed'] is False
    assert_world_unchanged(record,before)


def test_missing_child_stays_missing_with_real_graph_failure_and_parent_reference(tmp_path):
    parent=tmp_path/'production_graph_process';parent.mkdir()
    (parent/'parent_results.json').write_text(json.dumps(dict(failure='constructed original update watchdog')))
    graph=MockGraph(failure='constructed original update watchdog');record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,MockCamera(),graph)>=2
    assert not (tmp_path/'production_graph/results.json').exists()
    failure=record['production_graph_failure']
    assert failure['first_failure']==graph.failure and failure['child_summary_missing']
    assert failure['parent_result']['path']==str(parent/'parent_results.json')
    assert record['production_graph'] is None
    assert record['original_task_result']==graph.start_response
    assert [x['stage'] for x in record['finalization_failures']]==['graph.summary']
    assert_world_unchanged(record,before)


@pytest.mark.parametrize('existing_child',[False,True])
def test_graph_summary_exception_keeps_actual_file_presence_and_original_failure(tmp_path,monkeypatch,existing_child):
    if existing_child:child(tmp_path)
    graph=MockGraph(failure='constructed primary graph failure');record=result();before=deepcopy(record)
    def fail(*_):raise OSError('constructed summary read error')
    monkeypatch.setattr(worker_finalization,'sealed_graph_result',fail)
    assert finalize_components(record,tmp_path,MockCamera(),graph)>=2
    assert graph.closed
    assert record['production_graph_failure']['first_failure']==graph.failure
    assert record['production_graph_failure']['child_summary_missing'] is not existing_child
    assert (record['production_graph'] is not None)==existing_child
    assert record['original_task_result']==graph.start_response
    assert record['finalization_failures'][0]['stage']=='graph.summary'
    assert_world_unchanged(record,before)


def test_unavailable_start_response_cannot_erase_the_world_summary(tmp_path):
    class UnreadableGraph:
        failure='constructed actual transport failure'
        close_called=False
        def close(self):self.close_called=True
        @property
        def start_response(self):raise RuntimeError('constructed snapshot unavailable')
    graph=UnreadableGraph();record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,None,graph)>=2
    assert graph.close_called and record['original_task_result'] is None
    assert record['production_graph_failure']['first_failure']==graph.failure
    assert record['production_graph_failure']['child_summary_missing'] is True
    assert [x['stage'] for x in record['finalization_failures']]==['graph.summary','graph.start_response']
    assert_world_unchanged(record,before)


def test_nonzero_cleanup_returns_are_saved_separately_and_cannot_claim_success(tmp_path):
    child(tmp_path);camera=MockCamera(returned=7);graph=MockGraph(returned=-9);record=result()
    assert finalize_components(record,tmp_path,camera,graph)>=2
    assert [(x['stage'],x['returncode']) for x in record['finalization_failures']]==[
        ('camera.close',7),('graph.close',-9)]
    assert record['success'] is None and record['aggregate_acceptance_passed'] is False


def test_post_close_real_mock_metrics_are_separate_from_worker_augmented_record(tmp_path):
    class MetricsCamera(MockCamera):
        def metrics(self):
            assert self.close_called
            return dict(fixture='explicit Mock camera',durability=dict(fsync_complete=True))
    child(tmp_path);camera=MetricsCamera();graph=MockGraph();record=result()
    prior=dict(frames=4,algorithm_received_frames=3,source='caller Mock frame record')
    record['rgbd_metrics']=deepcopy(prior)
    assert finalize_components(record,tmp_path,camera,graph)==0
    assert graph.closed and record['rgbd_metrics']==prior
    assert record['rgbd_final_metrics']==dict(fixture='explicit Mock camera',durability=dict(fsync_complete=True))


def test_camera_metrics_failure_still_closes_graph_and_keeps_original_metrics(tmp_path):
    class MetricsCamera(MockCamera):
        def metrics(self):raise RuntimeError('constructed post-close metrics failure')
    child(tmp_path);camera=MetricsCamera();graph=MockGraph();record=result();before=deepcopy(record)
    record['rgbd_metrics']=dict(frames=4,algorithm_received_frames=3)
    assert finalize_components(record,tmp_path,camera,graph)>=2
    assert camera.close_called and graph.closed
    assert [x['stage'] for x in record['finalization_failures']]==['camera.metrics']
    assert record['rgbd_metrics']==dict(frames=4,algorithm_received_frames=3)
    assert 'rgbd_final_metrics' not in record
    assert_world_unchanged(record,before)


def test_absent_optional_components_do_not_manufacture_graph_or_grasp_data(tmp_path):
    record=result();before=deepcopy(record)
    assert finalize_components(record,tmp_path,None,None)==0
    assert 'production_graph' not in record and 'original_task_result' not in record
    assert record['success'] is None
    assert_world_unchanged(record,before)
