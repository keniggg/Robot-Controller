"""Budget/clock contract tests, not physical experiments."""
import json

import pytest

from simulation_validation.source_motion_budget import validate_budget, pacing_delay, sensor_capture_hz


def component(tmp_path, required=280.472):
    path=tmp_path/'component.json'
    path.write_text(json.dumps(dict(kind='source_pregrasp_controller_component',prepared=True,
        source_execution_authorized=False,required_sim_sec=required)))
    return path


def test_long_source_curve_keeps_original_wall_bound(tmp_path):
    path=component(tmp_path)
    validate_budget(280.472,120.,1,4.,path)
    with pytest.raises(ValueError):validate_budget(280.472,121.,1,4.,path)


@pytest.mark.parametrize('seconds,rounds,scale',[(280.,1,4.),(281.,1,4.),(280.472,2,4.),
    (280.472,1,4.01),(601.,1,4.),(float('nan'),1,1.),(60.,1,float('inf'))])
def test_extended_budget_cannot_truncate_inflate_repeat_or_be_nonfinite(tmp_path,seconds,rounds,scale):
    with pytest.raises(ValueError):validate_budget(seconds,120.,rounds,scale,component(tmp_path))


def test_ordinary_experiments_keep_original_horizon_and_cannot_be_accelerated():
    validate_budget(120.,120.,10)
    with pytest.raises(ValueError):validate_budget(121.,120.,1)
    with pytest.raises(ValueError):validate_budget(60.,120.,1,4.)


def test_pacing_changes_wait_only_and_does_not_catch_up_by_faking_steps():
    assert pacing_delay(100.,12.,101.,4.)==2.
    assert pacing_delay(100.,12.,101.,1.)==11.
    assert pacing_delay(100.,12.,104.,4.)==0.


def test_unprepared_or_task_authorized_metadata_cannot_enable_extension(tmp_path):
    path=component(tmp_path)
    cfg=json.loads(path.read_text());cfg['source_execution_authorized']=True
    path.write_text(json.dumps(cfg))
    with pytest.raises(ValueError):validate_budget(280.472,120.,1,4.,path)


def test_historical_observation_uses_same_bounds_without_reclassifying_the_plan(tmp_path):
    path=component(tmp_path)
    cfg=json.loads(path.read_text());cfg['kind']='historical_observation_controller_component'
    path.write_text(json.dumps(cfg))
    validate_budget(280.472,120.,1,4.,path)
    with pytest.raises(ValueError):validate_budget(280.472,120.,2,4.,path)


def test_display_cadence_never_changes_algorithm_camera_sampling():
    params={'/camera/fps':30.,'/camera/publish_fps':15.}
    assert sensor_capture_hz(params,time_scale=4.)==15.
    with pytest.raises(ValueError):sensor_capture_hz(params,diagnostic_hz=1.)
    assert sensor_capture_hz(diagnostic_hz=1.)==1.
    assert sensor_capture_hz()==5.


@pytest.mark.parametrize('hz',[0.,-.1,5.1,float('nan'),float('inf'),True])
def test_invalid_diagnostic_rates_reject(hz):
    with pytest.raises(ValueError):sensor_capture_hz(diagnostic_hz=hz)


def continuity_args(tmp_path):
    from types import SimpleNamespace
    path=component(tmp_path,74.138)
    cfg=json.loads(path.read_text());cfg['kind']='historical_observation_controller_component'
    path.write_text(json.dumps(cfg))
    return SimpleNamespace(observation_sensor_continuity=True,rounds=1,time_scale=1.,
        round_sim_sec=104.138,max_wall_sec=900.,trajectory_component=path,
        production_graph_config='frozen-source',initial_scene='admitted-world',qualify_stability=True,
        virtual_execution=False,diagnostic_rgbd_hz=None)


def test_explicit_continuity_budget_does_not_extend_ordinary_display_batch(tmp_path):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=continuity_args(tmp_path);validate_run_budget(args)
    args.observation_sensor_continuity=False
    with pytest.raises(ValueError):validate_run_budget(args)


@pytest.mark.parametrize('field,value',[('rounds',2),('time_scale',2.),('max_wall_sec',901.),
    ('round_sim_sec',105.),('round_sim_sec',74.),('production_graph_config',None),
    ('initial_scene',None),('qualify_stability',False),('virtual_execution',True),
    ('diagnostic_rgbd_hz',1.),('max_wall_sec',float('nan'))])
def test_continuity_requires_single_owner_original_sampling_and_finite_bound(tmp_path,field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=continuity_args(tmp_path);setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def task_args():
    from types import SimpleNamespace
    return SimpleNamespace(complete_task_study=True,observation_sensor_continuity=False,
        rounds=1,time_scale=1.,production_graph_config='record',native_moveit_build='build',
        virtual_execution=True,twin_scene_manifest='scene',twin_qualification='proof',
        qualify_stability=True,trajectory_component=None,motion_stage=None,
        diagnostic_rgbd_hz=None,round_sim_sec=180.,max_wall_sec=1200.)


def test_complete_task_outer_lifetime_is_explicit_and_keeps_default_unchanged():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=task_args();validate_run_budget(args)
    args.complete_task_study=False
    with pytest.raises(ValueError):validate_run_budget(args)


@pytest.mark.parametrize('field,value',[('rounds',2),('time_scale',2.),('max_wall_sec',1701.),
    ('round_sim_sec',301.),('round_sim_sec',float('inf')),('production_graph_config',None),
    ('native_moveit_build',None),('qualify_stability',False),('virtual_execution',False),
    ('twin_qualification',None),('trajectory_component','recorded-motion'),('diagnostic_rgbd_hz',1.)])
def test_complete_task_has_single_owner_finite_horizon_and_qualified_prediction(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=task_args();setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def observation_task_args():
    from types import SimpleNamespace
    return SimpleNamespace(observation_task_study=True,complete_task_study=False,
        observation_sensor_continuity=False,rounds=1,time_scale=1.,
        production_graph_config='frozen-record',native_moveit_build='frozen-build',
        virtual_execution=True,qualify_stability=True,telemetry_rgbd=True,
        record_sensor_stream=True,nominal_camera_registration='frozen-optics',
        measured_camera_configuration='frozen-installation',initial_scene='frozen-world',
        gpu_inference_channel='fresh-session',twin_scene_manifest=None,twin_qualification=None,
        trajectory_component=None,motion_stage=None,initial_checkpoint=None,sensor_fault=None,
        diagnostic_rgbd_hz=None,round_sim_sec=120.,max_wall_sec=600.)


def test_observation_outer_budget_does_not_supply_contact_qualification_or_change_defaults():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=observation_task_args();before=vars(args).copy();validate_run_budget(args)
    assert vars(args)==before and args.twin_qualification is None
    args.observation_task_study=False
    with pytest.raises(ValueError):validate_run_budget(args)


@pytest.mark.parametrize('field,value',[
    ('complete_task_study',True),('observation_sensor_continuity',True),
    ('rounds',2),('time_scale',2.),('max_wall_sec',901.),('max_wall_sec',float('nan')),
    ('max_wall_sec',True),('round_sim_sec',121.),('round_sim_sec',float('inf')),
    ('production_graph_config',None),('native_moveit_build',None),('virtual_execution',False),
    ('qualify_stability',False),('telemetry_rgbd',False),('record_sensor_stream',False),
    ('nominal_camera_registration',None),('measured_camera_configuration',None),
    ('initial_scene',None),('gpu_inference_channel',None),('twin_scene_manifest','scene'),
    ('twin_qualification','partial-proof'),('trajectory_component','recorded'),
    ('motion_stage','other-owner'),('initial_checkpoint','old-state'),
    ('sensor_fault','extra-factor'),('diagnostic_rgbd_hz',1.)])
def test_observation_study_requires_finite_single_owner_current_sensor_inputs(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=observation_task_args();setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def test_explicit_derived_observation_inputs_keep_original_owner_and_contact_boundary():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=observation_task_args()
    args.observation_sensor_stress=True;args.sensor_fault='frozen-derived-depth-config'
    before=vars(args).copy();validate_run_budget(args)
    assert vars(args)==before and args.twin_qualification is None
    args.observation_sensor_stress=False
    with pytest.raises(ValueError):validate_run_budget(args)


@pytest.mark.parametrize('field,value',[
    ('sensor_fault',None),('observation_task_study',False),('rounds',2),
    ('time_scale',2.),('virtual_execution',False),('record_sensor_stream',False),
    ('twin_qualification','partial-contact-proof'),('max_wall_sec',901.),
    ('diagnostic_rgbd_hz',1.),('trajectory_component','another-motion-owner'),
])
def test_derived_observation_mode_cannot_extend_other_scopes_or_supply_authority(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=observation_task_args()
    args.observation_sensor_stress=True;args.sensor_fault='frozen-derived-depth-config'
    setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def closure_args():
    args=observation_task_args();args.observation_task_study=False
    args.closure_phase_study=True;args.closure_phase_qualification='separate-physical-proof'
    args.twin_scene_manifest='phase-source-robot';return args


def test_closure_phase_is_explicit_and_does_not_change_original_budget_values():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();before=vars(args).copy();validate_run_budget(args)
    assert vars(args)==before and args.twin_qualification is None


@pytest.mark.parametrize('field,value',[
    ('closure_phase_study',False),('closure_phase_qualification',None),('twin_qualification','original-proof'),
    ('observation_task_study',True),('complete_task_study',True),('rounds',2),('time_scale',2.),
    ('round_sim_sec',301.),('max_wall_sec',1701.),('virtual_execution',False),('qualify_stability',False),
    ('gpu_inference_channel',None),('initial_scene',None),('twin_scene_manifest',None),('sensor_fault','derived')])
def test_phase_cannot_inherit_other_authority_or_extend_original_outer_bounds(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def test_explicit_closure_depth_stress_preserves_physical_qualification_and_budgets():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();args.closure_sensor_stress=True;args.sensor_fault='frozen-depth-config'
    before=vars(args).copy();validate_run_budget(args)
    assert vars(args)==before and args.twin_qualification is None
    assert args.closure_phase_qualification=='separate-physical-proof'


@pytest.mark.parametrize('field,value',[
    ('sensor_fault',None),('closure_sensor_stress',False),('closure_phase_study',False),
    ('closure_phase_qualification',None),('observation_sensor_stress',True),
    ('observation_task_study',True),('complete_task_study',True),
    ('record_sensor_stream',False),('rounds',2),('time_scale',2.),
    ('round_sim_sec',301.),('max_wall_sec',1701.),('virtual_execution',False),
    ('twin_qualification','other-proof'),('initial_checkpoint','old-state'),
    ('initial_scene',None),('twin_scene_manifest',None),('qualify_stability',False)])
def test_closure_depth_stress_cannot_supply_authority_or_extend_scope(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();args.closure_sensor_stress=True;args.sensor_fault='frozen-depth-config'
    setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def test_source_time_closure_covers_frozen_long_curve_without_changing_source_values():
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();args.task_clock='physics';args.round_sim_sec=360.;args.max_wall_sec=1700.
    before=vars(args).copy();validate_run_budget(args)
    assert vars(args)==before
    args.task_clock='wall'
    with pytest.raises(ValueError):validate_run_budget(args)


@pytest.mark.parametrize('field,value',[
    ('round_sim_sec',360.002),('round_sim_sec',float('nan')),('round_sim_sec',True),
    ('max_wall_sec',1701.),('max_wall_sec',float('inf')),('rounds',2),('time_scale',2.),
    ('closure_phase_study',False),('closure_phase_qualification',None),
    ('virtual_execution',False),('twin_scene_manifest',None)])
def test_source_time_resource_extension_retains_single_owner_and_finite_bound(field,value):
    from simulation_validation.source_motion_budget import validate_run_budget
    args=closure_args();args.task_clock='physics';args.round_sim_sec=360.;args.max_wall_sec=1700.
    setattr(args,field,value)
    with pytest.raises(ValueError):validate_run_budget(args)


def test_source_time_does_not_extend_unrelated_full_task_or_observation_scope():
    from simulation_validation.source_motion_budget import validate_run_budget
    for args in [task_args(),observation_task_args()]:
        args.task_clock='physics';args.round_sim_sec=360.
        with pytest.raises(ValueError):validate_run_budget(args)
