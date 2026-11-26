"""Real runtime sealing entry points with constructed files; no world stepping."""
import json
import os
import sys
from copy import deepcopy
from pathlib import Path

import pytest

from . import a_physics_run, a_physics_worker
from .sensor_finalization import binding


def owned_records(output, *, origin=1630_000_000_000):
    sensor=output/'sensor_process';sensor.mkdir()
    (sensor/'runtime.json').write_text(json.dumps(dict(pid=os.getpid())))
    (output/'stepping_finished.json').write_text(json.dumps(dict(
        kind='mujoco_physical_stepping_finished',run_id='owned',real_steps=100,
        finished_monotonic_ns=origin)))
    return binding(output,'owned')


def publish_progress(output, expected, *, done, now, completed=False, files=1):
    row=dict(expected,phase='completed' if completed else 'files',files_done=files,
        directories_done=1 if completed else 0,bytes_done=files*10,
        total_files=2,total_directories=1,
        last_completed_monotonic_ns=done,observed_monotonic_ns=now)
    (output/'sensor_process/finalization_progress.json').write_text(json.dumps(row))
    return row


def supervise(output, now_ns, *, watchdog=None, process=True, stalled=False,
              steps=100, physical_deadline=1640., deadline=1700.):
    return a_physics_run.supervise_finalization(output,'owned',steps,now_ns,
        process_rgbd=process,physical_deadline=physical_deadline,deadline=deadline,
        closing_reserve_sec=60. if process else 10.,stalled=stalled,watchdog=watchdog)


def test_finished_owner_can_seal_past_physical_cutoff_under_original_total(tmp_path):
    expected=owned_records(tmp_path)
    publish_progress(tmp_path,expected,done=1635_000_000_000,now=1641_000_000_000)
    watch=supervise(tmp_path,1641_000_000_000)
    assert watch.expected['owner_real_steps']==100
    publish_progress(tmp_path,expected,done=1645_000_000_000,now=1645_000_000_000,
                     completed=True,files=2)
    assert supervise(tmp_path,1645_000_000_000,watchdog=watch) is watch
    # Completed sealing may wait for graph.close beyond the idle limit; its
    # original physical-completion origin still bounds the entire wait.
    assert supervise(tmp_path,1689_000_000_000,watchdog=watch) is watch
    with pytest.raises(TimeoutError,match='absolute_60s'):
        supervise(tmp_path,1690_000_000_001,watchdog=watch)


def test_no_completion_marker_cannot_spend_the_sixty_second_physical_reserve(tmp_path):
    assert supervise(tmp_path,1639_000_000_000) is None
    with pytest.raises(TimeoutError,match='overall_wall_budget'):
        supervise(tmp_path,1640_000_000_000)


def test_clean_sensor_completion_cannot_extend_the_1700_total_bound(tmp_path):
    expected=owned_records(tmp_path,origin=1640_000_000_000)
    publish_progress(tmp_path,expected,done=1645_000_000_000,now=1645_000_000_000,
                     completed=True,files=2)
    watch=supervise(tmp_path,1699_000_000_000)
    with pytest.raises(TimeoutError,match='overall_wall_budget'):
        supervise(tmp_path,1700_000_000_000,watchdog=watch)


@pytest.mark.parametrize('fault',['new_step','marker_changed','marker_removed','wrong_run'])
def test_runtime_rechecks_fixed_physical_owner_during_sealing(tmp_path,fault):
    expected=owned_records(tmp_path)
    publish_progress(tmp_path,expected,done=1635_000_000_000,now=1636_000_000_000)
    watch=supervise(tmp_path,1636_000_000_000)
    marker=tmp_path/'stepping_finished.json';steps=100
    if fault=='new_step':steps=101
    elif fault=='marker_removed':marker.unlink()
    else:
        row=json.loads(marker.read_bytes())
        row['real_steps' if fault=='marker_changed' else 'run_id']=101 if fault=='marker_changed' else 'other'
        marker.write_text(json.dumps(row))
    with pytest.raises((ValueError,FileNotFoundError)):
        supervise(tmp_path,1637_000_000_000,steps=steps,watchdog=watch)


def test_runtime_keeps_one_progress_watchdog_instead_of_renewing_on_heartbeats(tmp_path):
    expected=owned_records(tmp_path)
    publish_progress(tmp_path,expected,done=1635_000_000_000,now=1636_000_000_000)
    watch=supervise(tmp_path,1636_000_000_000)
    publish_progress(tmp_path,expected,done=1635_000_000_000,now=1650_000_000_001)
    with pytest.raises(TimeoutError,match='no_completed_work_15s'):
        supervise(tmp_path,1650_000_000_001,watchdog=watch)


def test_ordinary_nonprocess_completion_still_uses_original_ten_second_path(tmp_path):
    owned_records(tmp_path,origin=100_000_000_000)
    assert supervise(tmp_path,106_000_000_000,process=False,stalled=True) is None
    with pytest.raises(TimeoutError,match='worker_finalization_timeout'):
        supervise(tmp_path,110_000_000_001,process=False,stalled=True)


def test_five_second_physical_stall_still_needs_a_real_owner_marker(tmp_path):
    with pytest.raises(TimeoutError,match='physical_progress_watchdog_5s'):
        supervise(tmp_path,100_000_000_000,stalled=True)


def test_headless_process_uses_same_reserve_and_ordinary_headless_window_is_unchanged():
    process=a_physics_worker.headless_release('owned',1700.,True,100_000_000_000)
    ordinary=a_physics_worker.headless_release('owned',1700.,False,100_000_000_000)
    assert process==dict(run_id='owned',deadline_monotonic_ns=1740_000_000_000,closing_reserve_sec=60.)
    assert ordinary==dict(run_id='owned',deadline_monotonic_ns=1800_000_000_000,closing_reserve_sec=0.)


def test_owner_marker_is_complete_on_first_visibility_and_cannot_refresh_its_clock(tmp_path,monkeypatch):
    marker=dict(kind='mujoco_physical_stepping_finished',run_id='owned',real_steps=100,
                finished_monotonic_ns=100_000_000_000)
    path=tmp_path/'stepping_finished.json';replace=Path.replace;seen=[]
    def before_rename(temporary,target):
        assert target==path and not path.exists()
        seen.append(json.loads(temporary.read_bytes()))
        return replace(temporary,target)
    monkeypatch.setattr(Path,'replace',before_rename)
    a_physics_worker.publish_stepping_finished(tmp_path,marker)
    assert seen==[marker] and json.loads(path.read_bytes())==marker
    original=path.read_bytes()
    with pytest.raises(FileExistsError,match='already published'):
        a_physics_worker.publish_stepping_finished(tmp_path,dict(marker,finished_monotonic_ns=101_000_000_000))
    assert path.read_bytes()==original


def test_short_process_budget_is_rejected_by_worker_cli_before_model_or_sensor_start(monkeypatch):
    monkeypatch.setattr(sys,'argv',['worker','--static-scene','missing-scene',
        '--static-zip','missing.zip','--run-id','owned','--process-rgbd','--max-wall-sec','60'])
    with pytest.raises(ValueError,match='60-second sealing reserve'):
        a_physics_worker.main()


@pytest.mark.parametrize('module',[a_physics_run,a_physics_worker])
def test_runtime_cli_retains_explicit_isolated_candidate_and_sensor_flags(module,monkeypatch,capsys):
    monkeypatch.setattr(sys,'argv',['entry','--help'])
    with pytest.raises(SystemExit) as stopped:module.main()
    assert stopped.value.code==0
    help_text=capsys.readouterr().out
    for flag in ('--reference-write-barrier-candidate','--actuation-response-candidate',
                 '--process-rgbd','--task-clock','--max-wall-sec'):
        assert flag in help_text


def test_worker_tail_saves_primary_world_and_closes_graph_even_when_camera_fails(tmp_path):
    calls=[]
    class Camera:
        def close(self):
            calls.append('camera.close');raise OSError('constructed fsync error')
        def metrics(self):return dict(after_close=True)
    class Graph:
        start_response=dict(success=False,reason='original physical reference rejection')
        failure=None
        frame_count=4
        def close(self):
            calls.append('graph.close')
            child=tmp_path/'production_graph';child.mkdir()
            (child/'results.json').write_text(json.dumps(self.start_response))
    world=dict(rounds=[dict(termination='REFERENCE_RELEASE_NOT_SAME_WIRE',metrics=dict(physical_steps=100))],
        total_physical_steps=100,success=None,full_autonomous_grasp=False)
    original=deepcopy(world)
    assert a_physics_worker.seal_worker_result(world,tmp_path,Camera(),Graph())==2
    saved=json.loads((tmp_path/'worker_results.json').read_bytes())
    for key,value in original.items():assert saved[key]==value
    assert calls==['camera.close','graph.close']
    assert saved['production_graph']['path']==str(tmp_path/'production_graph/results.json')
    assert saved['finalization_failures'][0]['stage']=='camera.close'
    assert saved['rgbd_final_metrics']==dict(after_close=True)
    assert saved['rgbd_metrics']['algorithm_received_frames']==4
    assert saved['rgbd_metrics']['images_passed_to_algorithm'] is True
    assert saved['finalization_complete'] is False
    assert saved['aggregate_acceptance_passed'] is False


def test_worker_tail_without_optional_components_keeps_unknown_success_and_true_steps(tmp_path):
    world=dict(rounds=[],total_physical_steps=0,success=None,full_autonomous_grasp=False)
    assert a_physics_worker.seal_worker_result(world,tmp_path,None,None)==0
    saved=json.loads((tmp_path/'worker_results.json').read_bytes())
    assert saved['success'] is None and saved['total_physical_steps']==0
    assert saved['rounds']==[] and saved['finalization_complete'] is True
    assert 'production_graph' not in saved


@pytest.mark.parametrize('fault',['metrics','export'])
def test_preclose_collection_failure_still_closes_graph_and_preserves_world_summary(tmp_path,fault):
    calls=[]
    class Camera:
        closed=False
        def metrics(self):
            if fault=='metrics' and not self.closed:raise ValueError('constructed pre-close metrics failure')
            return dict(real_camera_record=True)
        def export_packet(self):
            calls.append('export')
            if fault=='export':raise OSError('constructed export failure')
            return dict(exported=True)
        def close(self):self.closed=True;calls.append('camera.close')
    class Graph:
        start_response=dict(success=False,reason='primary termination')
        failure=None
        frame_count=2
        def close(self):
            calls.append('graph.close');child=tmp_path/'production_graph';child.mkdir()
            (child/'results.json').write_text(json.dumps(self.start_response))
    world=dict(rounds=[dict(termination='primary termination')],total_physical_steps=100,
        success=None,stability_qualified=True)
    original=deepcopy(world)
    assert a_physics_worker.seal_worker_result(world,tmp_path,Camera(),Graph(),export_sensor_packet=True)==2
    saved=json.loads((tmp_path/'worker_results.json').read_bytes())
    for key,value in original.items():assert saved[key]==value
    assert calls==['export','camera.close','graph.close']
    assert saved['finalization_failures'][0]['stage']=='camera.'+('metrics' if fault=='metrics' else 'export_packet')
    assert saved['finalization_failures'][0]['phase']=='pre_close'
    assert 'Traceback' in saved['finalization_failures'][0]['traceback']
    assert saved['rgbd_final_metrics']==dict(real_camera_record=True)
    assert saved['production_graph'] is not None
    if fault=='export':
        assert 'sensor_export' not in saved
        assert saved['rgbd_metrics']['algorithm_received_frames']==2
    else:assert saved['sensor_export']==dict(exported=True)


def test_unqualified_dynamic_preparation_keeps_original_no_export_reason(tmp_path):
    class Camera:
        def metrics(self):return {}
        def close(self):return None
        def export_packet(self):raise AssertionError('unqualified export must not run')
    world=dict(rounds=[],total_physical_steps=0,success=None,stability_qualified=False)
    assert a_physics_worker.seal_worker_result(world,tmp_path,Camera(),None,export_sensor_packet=True)==0
    saved=json.loads((tmp_path/'worker_results.json').read_bytes())
    assert saved['sensor_export']==dict(exported=False,reason='dynamic preparation did not qualify')
