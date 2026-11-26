"""Constructed provenance/option fixtures, never evidence of actual physics."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace as NS
import pytest

from .render_physics_history import build_inputs,validate_inputs,validate_baseline


def baseline_options():
    return NS(headless=True,qualify_stability=True,mimic_solver_contrast=True,
        initial_scene='mock',world_object='mock',nominal_camera_registration='mock',
        measured_camera_configuration='mock',rounds=1,time_scale=1.,task_clock='wall',
        profile='mimic_adjacent_implicit',opening_m=.045,graph_thread_switch_ms=0,
        idle_planning_delay_ms=0.,private_memory_policy='default',round_sim_sec=8.,max_wall_sec=90.)


@pytest.mark.parametrize('field,value',[(None,None),('telemetry_rgbd',True),('production_graph_config','mock'),
    ('closure_phase_study',True),('trajectory_component','mock'),('round_sim_sec',8.01),
    ('max_wall_sec',90.01),('rounds',2),('opening_m',.05),('task_clock','physics')])
def test_fixed_target_scope_cannot_start_task_images_or_extended_motion(field,value):
    args=baseline_options()
    if field is None:validate_baseline(args)
    else:
        setattr(args,field,value)
        with pytest.raises(ValueError):validate_baseline(args)


def write(root,name,value):
    path=root/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(value))


def fixture(root):
    run='constructed-mock';sha='a'*64;epoch=1794400000000000123
    write(root,'scene/manifest.json',dict(run_id=run,model_sha256=sha,state_size=2))
    write(root,'scene/frames.json',[dict(real_mj_step_calls=0,simulation_time_sec=0.,state=[0.,.2],run_id=run,producer_utc_ns=epoch)])
    write(root,'configuration_criteria.json',dict(render_state_baseline=True,telemetry_rgbd=False,
        virtual_execution=False,production_graph_config=None,round_sim_sec=.24,qualification_enabled=True))
    write(root,'worker_results.json',dict(total_physical_steps=120,rounds=[dict(termination='completed',
        numeric_and_limits_completed=True,stability_qualified=True,qpos_written_after_reset=False)]))
    write(root,'isolation_result.json',dict(passed=True,returncode=0,source_changed=[],boundary_attempts=[],import_violations=[]))
    path=root/'round_00/trajectory.jsonl';path.parent.mkdir()
    rows=[dict(run_id=run,model_sha256=sha,real_mj_step_calls=i,round_step=i,cycle=0,
        phase='gravity_hold',mode='live_mj_step',hardware_connected=False,state=[i*.002,.2],
        simulation_time_sec=i*.002,sequence=i,producer_utc_ns=epoch+i,producer_monotonic_ns=1000+i) for i in range(1,121)]
    path.write_text(''.join(json.dumps(r)+'\n' for r in rows));return epoch


def test_new_first_render_inputs_preserve_actual_state_and_frozen_clock_without_prior_image_claim(tmp_path):
    epoch=fixture(tmp_path);value=build_inputs(tmp_path);validate_inputs(value)
    assert value['prior_images_available'] is False and value['original_capture_hz'] is None
    assert len(value['captures'])==120 and value['new_physics_steps']==0
    for i,row in enumerate(value['captures'],1):
        assert row['state']==[i*.002,.2] and row['original_frame_index']==i
        assert row['stamp_ns']==epoch+round(i*.002*1e9)
        assert 'original_depth' not in row and 'original_sensor' not in row


@pytest.mark.parametrize('field,value',[('stamp_ns',1),('state',[.002,99.]),('source_trace_line',119),('epoch_ns',1)])
def test_changed_frozen_time_state_or_line_identity_rejects(tmp_path,field,value):
    fixture(tmp_path);inputs=build_inputs(tmp_path);inputs['captures'][0][field]=value
    with pytest.raises(ValueError):validate_inputs(inputs)


@pytest.mark.parametrize('fault',['failed','prescribed','unstable','wrong_model','missing_step','hardware','changed_trace'])
def test_failed_or_unbound_source_is_not_accepted_as_historical_physics(tmp_path,fault):
    fixture(tmp_path);inputs=build_inputs(tmp_path)
    if fault in ('failed','prescribed','unstable'):
        path=tmp_path/'worker_results.json';d=json.loads(path.read_bytes());r=d['rounds'][0]
        if fault=='failed':r['termination']='failure'
        if fault=='prescribed':r['qpos_written_after_reset']=True
        if fault=='unstable':r['stability_qualified']=False
        path.write_text(json.dumps(d))
    else:
        path=tmp_path/'round_00/trajectory.jsonl';rows=list(map(json.loads,path.read_text().splitlines()))
        if fault=='wrong_model':rows[1]['model_sha256']='b'*64
        if fault=='missing_step':rows.pop(1)
        if fault=='hardware':rows[1]['hardware_connected']=True
        if fault=='changed_trace':rows[1]['state'][1]=.3
        path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    with pytest.raises(ValueError):validate_inputs(inputs)
    if fault!='changed_trace':
        with pytest.raises(ValueError):build_inputs(tmp_path)
