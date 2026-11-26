"""Constructed interface/initialization checks; no mj_step or tracking claims."""
from copy import deepcopy
import hashlib
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from .main_motion_speed_diagnostic import (
    DT, MainMotionSpeedDiagnostic, horizon, retime_request, selected_row,
    validate_checkpoint, validate_worker_scope)


def test_exact_row_selection_retains_original_bytes_and_rejects_ambiguity(tmp_path):
    source = tmp_path/'rows.jsonl'
    wanted = b'{"sequence":4440,"unrelated":0.4438}\n'
    source.write_bytes(b'{"sequence":1,"unrelated":4440}\n'+wanted)
    row, digest = selected_row(source, 'sequence', 4440)
    assert row['sequence'] == 4440 and digest == hashlib.sha256(wanted).hexdigest()
    assert source.read_bytes().endswith(wanted)
    with pytest.raises(ValueError, match='unavailable'):
        selected_row(source, 'sequence', 4438)
    source.write_bytes(wanted+wanted)
    with pytest.raises(ValueError, match='ambiguous'):
        selected_row(source, 'sequence', 4440)


@pytest.mark.parametrize('scaling', [.4, .8])
def test_retime_changes_only_scaling_and_keeps_frozen_path_and_start_distinct(scaling):
    row = dict(request=dict(operation='retime', start=[.01]*6, path=[[0.]*6, [.2]*6],
        velocity_scaling=.2, acceleration_scaling=.3, right_finger_position_m=.025, objects=[]),
        result=dict(solved=True))
    original = deepcopy(row)
    params = {'/robot/strict_execution_velocity_scaling':scaling, '/robot/strict_execution_acceleration_scaling':.3}
    request = retime_request(row, params)
    assert row == original and request['path'] == original['request']['path']
    assert request['start'] != request['path'][0]
    changed = {k for k, v in request.items() if v != row['request'][k]}
    assert changed == {'velocity_scaling'}
    params['/robot/strict_execution_acceleration_scaling'] = .6
    with pytest.raises(ValueError, match='frozen'):
        retime_request(row, params)


@pytest.mark.parametrize('scaling', [.3, .6, 1., True, float('nan'), float('inf')])
def test_retime_rejects_undeclared_speed_values(scaling):
    row=dict(request=dict(operation='retime',path=[[0.]*6,[.2]*6],objects=[],
        velocity_scaling=.2,acceleration_scaling=.3),result=dict(solved=True))
    original=deepcopy(row)
    params={'/robot/strict_execution_velocity_scaling':scaling,
            '/robot/strict_execution_acceleration_scaling':.3}
    with pytest.raises(ValueError,match='undeclared'):
        retime_request(row,params)
    assert row==original


def checkpoint():
    manifest = dict(run_id='recorded', model_sha256='model', state_size=3)
    frame = dict(round_step=10, real_mj_step_calls=10, run_id='recorded', model_sha256='model',
        hardware_connected=False, mode='live_mj_step', state=[.02, .3, .4], simulation_time_sec=.02,
        measurement=dict(joint_qpos=[.1]*8, joint_qvel=[0.]*8, ctrl=[.2]*8))
    return frame, manifest


@pytest.mark.parametrize('field,value', [('round_step',9), ('real_mj_step_calls',11),
    ('model_sha256','other'), ('run_id','other'), ('hardware_connected',True),
    ('mode','mock'), ('state',[0., float('nan'), 0.]), ('simulation_time_sec',.04)])
def test_checkpoint_rejects_mixed_or_incomplete_physical_evidence(field, value):
    frame, manifest = checkpoint()
    validate_checkpoint(frame, manifest, 10)
    frame[field] = value
    with pytest.raises(ValueError):
        validate_checkpoint(frame, manifest, 10)


@pytest.mark.parametrize('duration,grace', [(float('nan'),8.), (float('inf'),8.), (True,8.),
    (0.,8.), (120.,8.), (1.,0.)])
def test_component_horizon_rejects_unbounded_or_invalid_values(duration, grace):
    with pytest.raises(ValueError):
        horizon(duration, grace)


def test_horizon_covers_original_next_step_start_and_goal_grace():
    value = horizon(48.123, 8.)
    assert 60.125 <= value < 60.1271
    assert abs(value/DT-round(value/DT)) < 1e-9


def scope():
    return NS(main_motion_speed_component='frozen.json', headless=True, qualify_stability=True,
        mimic_solver_contrast=True, world_object='world', nominal_camera_registration='cad',
        measured_camera_configuration='measured', rounds=1, time_scale=1.,
        profile='mimic_adjacent_implicit', feedback_model='sdk_encoder',
        round_sim_sec=60., max_wall_sec=120.)


@pytest.mark.parametrize('field,value', [('headless',False), ('rounds',2), ('pace',True),
    ('time_scale',4.), ('world_object',None), ('qualify_stability',False),
    ('mimic_solver_contrast',False), ('profile','original'), ('feedback_model','continuous'),
    ('production_graph_config','graph'), ('virtual_execution',True), ('initial_scene','scene'),
    ('initial_checkpoint','checkpoint'), ('trajectory_component','trajectory'), ('motion_stage','stage'),
    ('render_session','render'), ('telemetry_rgbd',True), ('record_sensor_stream',True),
    ('native_moveit_build','build'), ('actuation_response_candidate',True),
    ('max_wall_sec',121.), ('round_sim_sec',float('nan'))])
def test_component_scope_cannot_admit_a_second_owner_or_widen_budget(field, value):
    args = scope()
    validate_worker_scope(args)
    setattr(args, field, value)
    with pytest.raises(ValueError):
        validate_worker_scope(args)


def test_full_state_restore_changes_only_session_time_and_keeps_gravity_error():
    import mujoco as mj
    # Synthetic initialization fixture only: no mj_step and no physics claim.
    model = mj.MjModel.from_xml_string('<mujoco><worldbody><body><joint name="joint"/>'
        '<geom size=".1" mass="1"/></body></worldbody><actuator><position joint="joint"/></actuator></mujoco>')
    data = mj.MjData(model)
    data.time = 17.; data.qpos[0] = .13; data.qvel[0] = .004
    data.qacc_warmstart[0] = .05; data.ctrl[0] = .15
    spec = int(mj.mjtState.mjSTATE_INTEGRATION)
    saved = np.empty(mj.mj_stateSize(model, spec)); mj.mj_getState(model, data, saved, spec)
    item = MainMotionSpeedDiagnostic.__new__(MainMotionSpeedDiagnostic)
    item.c = dict(mj=mj, model=model, spec=spec)
    item.snapshot = dict(state=saved.tolist())
    restored = mj.MjData(model); item.restore(restored)
    actual = np.empty_like(saved); mj.mj_getState(model, restored, actual, spec)
    assert actual[0] == 0. and np.array_equal(actual[1:], saved[1:])
    assert restored.qpos[0] != restored.ctrl[0]


def test_sdk_observation_requires_prior_real_commit_and_checked_next_step():
    events = []
    class Execution:
        def commit_written(self, targets, seconds, step):
            events.append(('write', step+1)); self.expected = step+1
        def observe_step(self, seconds, step):
            assert self.expected == step
            events.append(('execution_observe', step))
    class Bus:
        def advance(self, stamp, run_timers): events.append(('advance', stamp))
        def drain(self): events.append(('drain',))
    class Driver:
        poll_hz = 10.
        def observe(self, positions, velocities, stamp, step, held, **kwargs):
            events.append(('actual_feedback', step))
            assert positions != held.tolist()
    item = MainMotionSpeedDiagnostic.__new__(MainMotionSpeedDiagnostic)
    item.steps = 0; item.execution = Execution(); item.bus = Bus(); item.driver = Driver()
    item.client = None; item.config = dict(diagnostic_source_epoch_ns=1_000_000_000)
    item.next_feedback_ns = 1_000_000_000; item.c = dict(actuators=list(range(8)))
    measurement = dict(joint_qpos=[.1]*8, joint_qvel=[0.]*8, aperture_m=.04)
    data = NS(time=DT, ctrl=np.full(8, .2))
    with pytest.raises(ValueError, match='owner step'):
        item.after_write(data.ctrl, 0., 1)
    item.after_write(data.ctrl, 0., 0)
    item.after_step(measurement, data, 1)
    assert item.steps == 1 and events.index(('write',1)) < events.index(('actual_feedback',1))
    assert events.index(('actual_feedback',1)) < events.index(('execution_observe',1))
    with pytest.raises(ValueError, match='next checked'):
        item.after_step(measurement, data, 1)


def test_restore_and_runtime_component_never_own_physics_steps():
    import ast
    from pathlib import Path
    source = Path(__file__).with_name('main_motion_speed_diagnostic.py').read_text()
    tree = ast.parse(source)
    assert not [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute) and node.func.attr == 'mj_step']
