"""Finite display pacing for a frozen source trajectory, never physics scaling."""
import json
import math
from pathlib import Path


def validate_budget(sim_seconds, wall_seconds, rounds, time_scale=1., component=None):
    values = (sim_seconds, wall_seconds, time_scale)
    if any(isinstance(v, bool) or not math.isfinite(v) for v in values):
        raise ValueError('finite experiment budget required')
    if not 0. < wall_seconds <= 120. or not 1 <= rounds <= 10:
        raise ValueError('original wall/round bounds remain required')
    if not 1. <= time_scale <= 4.:
        raise ValueError('display pacing scale must be in [1, 4]')
    if not 0. < sim_seconds <= 600.:
        raise ValueError('finite simulation horizon required')
    if sim_seconds <= 120. and time_scale == 1.:
        return
    if component is None or rounds != 1:
        raise ValueError('extended horizon/pacing requires one frozen trajectory component')
    cfg = json.loads(Path(component).read_bytes())
    required = cfg.get('required_sim_sec')
    if (cfg.get('kind') not in ('source_pregrasp_controller_component', 'historical_observation_controller_component')
            or cfg.get('prepared') is not True
            or cfg.get('source_execution_authorized') is not False
            or type(required) not in (int, float) or not math.isfinite(required)
            or not 0. < required <= 600.
            or not required <= sim_seconds <= required + .002):
        raise ValueError('budget must cover exactly the frozen component and terminal hold')


def pacing_delay(began, sim_seconds, now, time_scale):
    """Only intentional waiting changes. mj_step's dt and controls do not."""
    return max(0., began + sim_seconds / time_scale - now)


def validate_run_budget(args):
    """Bound each explicit study without changing production time or gates.

    Observation searches and recorded sensor continuity have separate scopes;
    neither can supply contact qualification. Ordinary bounds remain unchanged.
    """
    from .idle_planning_schedule import validate_delay
    validate_delay(getattr(args,'idle_planning_delay_ms',0.),
        closure_phase=bool(getattr(args,'closure_phase_study',False)))
    studies=('complete_task_study','observation_task_study','observation_sensor_continuity','closure_phase_study')
    if sum(bool(getattr(args,name,False)) for name in studies)>1:
        raise ValueError('only one explicitly scoped study may own the outer budget')
    phase=bool(getattr(args,'closure_phase_qualification',None))
    if phase!=bool(getattr(args,'closure_phase_study',False)):
        raise ValueError('separate closure proof requires explicit closure phase study')
    closure_stress=bool(getattr(args,'closure_sensor_stress',False))
    if closure_stress and not (phase and getattr(args,'sensor_fault',None)):
        raise ValueError('closure sensor stress requires explicit qualified phase and frozen depth fault')
    if phase:
        if (bool(getattr(args,'sensor_fault',None)) != closure_stress
                or getattr(args,'observation_sensor_stress',False)):
            raise ValueError('closure depth derivative requires its own explicit stress scope')
        required=('production_graph_config','native_moveit_build','virtual_execution','qualify_stability',
                  'telemetry_rgbd','record_sensor_stream','nominal_camera_registration',
                  'measured_camera_configuration','initial_scene','gpu_inference_channel','twin_scene_manifest')
        forbidden=('twin_qualification','trajectory_component','motion_stage','initial_checkpoint',
                   'diagnostic_rgbd_hz')
        if (args.rounds!=1 or args.time_scale!=1. or not all(getattr(args,n,None) for n in required)
                or any(getattr(args,n,None) for n in forbidden)):
            raise ValueError('closure phase requires one qualified original graph and sole physical owner')
        # The separately authorized source-time phase may cover its original
        # long checked curve plus approach/closure. This is only an experiment
        # resource ceiling; no original application deadline is extended.
        horizon=360. if getattr(args,'task_clock',None)=='physics' else 300.
        if (any(isinstance(v,bool) or not math.isfinite(v) for v in (args.round_sim_sec,args.max_wall_sec))
                or not 0.<args.round_sim_sec<=horizon or not 0.<args.max_wall_sec<=1700.):
            raise ValueError('closure phase exceeds explicit %.0f simulated / 1700 wall second bounds'%horizon)
        return
    sensor_stress=bool(getattr(args,'observation_sensor_stress',False))
    if sensor_stress and (not getattr(args,'observation_task_study',False)
                          or not getattr(args,'sensor_fault',None)):
        raise ValueError('derived observation sensor study requires the explicit observation task scope and a frozen fault configuration')
    if getattr(args,'observation_task_study',False):
        # A complete original observation search can outlast the ordinary
        # display component's 120s outer lifetime. Contact still stops at the
        # unavailable mandatory twin boundary; no partial proof enables it.
        required=('production_graph_config','native_moveit_build','virtual_execution',
                  'qualify_stability','telemetry_rgbd','record_sensor_stream',
                  'nominal_camera_registration','measured_camera_configuration',
                  'initial_scene','gpu_inference_channel')
        if (args.rounds!=1 or args.time_scale!=1.
                or not all(getattr(args,name,None) for name in required)
                or any(getattr(args,name,None) for name in ('twin_scene_manifest','twin_qualification',
                    'trajectory_component','motion_stage','initial_checkpoint'))
                or (getattr(args,'sensor_fault',None) and not sensor_stress)
                or args.diagnostic_rgbd_hz is not None):
            raise ValueError('observation task study requires one original sensor graph, sole virtual execution and unavailable contact twin')
        if (any(isinstance(v,bool) or not math.isfinite(v) for v in (args.round_sim_sec,args.max_wall_sec))
                or not 0.<args.round_sim_sec<=120. or not 0.<args.max_wall_sec<=900.):
            raise ValueError('observation task study is bounded to 120 simulated / 900 wall seconds')
        return
    if getattr(args,'complete_task_study',False):
        # Explicit later user authorization covers complete isolated tasks.
        # This is the outer experiment lifetime, never a planner/client TTL.
        if (args.observation_sensor_continuity or args.rounds!=1 or args.time_scale!=1.
                or not args.production_graph_config or not args.native_moveit_build
                or not args.virtual_execution or not args.twin_scene_manifest or not args.twin_qualification
                or not args.qualify_stability or args.trajectory_component or args.motion_stage
                or args.diagnostic_rgbd_hz is not None):
            raise ValueError('complete task study requires one original graph, qualified prediction and sole virtual execution owner')
        if any(isinstance(v,bool) or not math.isfinite(v) for v in (args.round_sim_sec,args.max_wall_sec)):
            raise ValueError('finite task study budgets required')
        if not 0.<args.round_sim_sec<=300. or not 0.<args.max_wall_sec<=1700.:
            raise ValueError('complete task study is bounded to 300 simulated / 1700 wall seconds')
        return
    if not args.observation_sensor_continuity:
        return validate_budget(args.round_sim_sec,args.max_wall_sec,args.rounds,args.time_scale,args.trajectory_component)
    if (args.rounds!=1 or args.time_scale!=1. or not args.trajectory_component
            or not args.production_graph_config or not args.initial_scene or not args.qualify_stability
            or args.virtual_execution or args.diagnostic_rgbd_hz is not None):
        raise ValueError('continuity requires one recorded motion owner and original-rate sensing; no task actuation')
    if any(isinstance(v,bool) or not math.isfinite(v) for v in (args.round_sim_sec,args.max_wall_sec)):
        raise ValueError('finite continuity budgets required')
    cfg=json.loads(Path(args.trajectory_component).read_bytes());required=cfg.get('required_sim_sec')
    if (cfg.get('kind')!='historical_observation_controller_component' or cfg.get('prepared') is not True
            or cfg.get('source_execution_authorized') is not False
            or type(required) not in (int,float) or not math.isfinite(required)
            or not 0<required<=600 or not 0<args.max_wall_sec<=900
            or not required<args.round_sim_sec<=min(600.,required+30.)):
        raise ValueError('continuity must cover one frozen movement and at most 30s subsequent sensing/planning')


def sensor_capture_hz(parameters=None, *, time_scale=1., diagnostic_hz=None):
    """An optional display-only cadence can never alter algorithm sampling."""
    if parameters is not None:
        if diagnostic_hz is not None:
            raise ValueError('diagnostic cadence cannot override production sensor input')
        return float(parameters.get('/camera/publish_fps', parameters['/camera/fps']))
    if diagnostic_hz is not None:
        if (isinstance(diagnostic_hz, bool) or not math.isfinite(diagnostic_hz)
                or not .1 <= diagnostic_hz <= 5.):
            raise ValueError('diagnostic-only RGB-D rate must be 0.1..5 Hz')
        return float(diagnostic_hz)
    return 2./time_scale if time_scale != 1. else 5.
