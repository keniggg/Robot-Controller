"""Finite real mj_step of derived A. No kinematic motion injection or devices."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import traceback

from .a_dynamic_model import prepare, BLOCKERS
from .a_model_semantics import PROFILES
from .evidence import reference, write_new
from .experiment_capture import atomic_json
from .experiment_runner import percentile
from .source_motion_budget import validate_run_budget, pacing_delay, sensor_capture_hz
from .finalization_watchdog import closing_reserve


def headless_release(run_id, max_wall_sec, process_rgbd, now_ns):
    """Use the same process-sealing reserve without enlarging a headless run."""
    reserve=closing_reserve(process_rgbd,max_wall_sec) if process_rgbd else 0.
    return dict(run_id=run_id,deadline_monotonic_ns=now_ns+round((max_wall_sec-reserve)*1e9),
                closing_reserve_sec=reserve)


def seal_worker_result(result, output, camera, graph, *, export_sensor_packet=False):
    """Save the already measured world even when either component close fails."""
    from .worker_finalization import finalize_components
    def failed(stage, error):
        result.setdefault('finalization_failures',[]).append(dict(stage=stage,phase='pre_close',
            type=type(error).__name__,message=str(error),traceback=''.join(
                traceback.format_exception(type(error),error,error.__traceback__))))
    try:
        result['rgbd_metrics']=camera.metrics() if camera else None
        if camera:
            result['rgbd_metrics']['images_passed_to_algorithm']=bool(graph and graph.frame_count)
            result['rgbd_metrics']['algorithm_received_frames']=graph.frame_count if graph else 0
    except BaseException as error:
        failed('camera.metrics',error)
    if export_sensor_packet:
        try:
            result['sensor_export']=(camera.export_packet() if result['stability_qualified'] else
                dict(exported=False,reason='dynamic preparation did not qualify'))
        except BaseException as error:
            failed('camera.export_packet',error)
    exit_code=finalize_components(result,output,camera,graph)
    write_new(Path(output)/'worker_results.json',result)
    return exit_code


def publish_stepping_finished(output, marker):
    """Expose one complete owner marker without renewing its sampled clock."""
    path=Path(output)/'stepping_finished.json'
    if path.exists() or path.is_symlink():
        raise FileExistsError('physical stepping completion was already published')
    atomic_json(path,marker)


def check_stop_deadline(output, run_id, deadline):
    """Recheck the existing owner stop/deadline before a delayed commit/step."""
    path=Path(output)/'display_stop.json'
    if path.exists():
        stop=json.loads(path.read_text())
        if stop.get('run_id')!=run_id:raise RuntimeError('STOP_IDENTITY_MISMATCH')
        reason=stop.get('reason','operator_stop')
        raise RuntimeError('WALL_BUDGET' if reason=='overall_wall_budget' else
            'OPERATOR_STOP' if reason=='operator_stop' else 'SUPERVISOR_STOP:'+str(reason))
    if time.monotonic()>=deadline:raise RuntimeError('WALL_BUDGET')


def timed_atomic(path, value):
    began=time.perf_counter_ns();raw=json.dumps(value,separators=(',',':'),allow_nan=False)
    serialized=time.perf_counter_ns()-began;began=time.perf_counter_ns()
    temporary=path.with_name(path.name+'.next');temporary.write_text(raw);temporary.replace(path)
    return serialized,time.perf_counter_ns()-began


def metrics(costs, simulated, controller, observation, serialization, publication, waiting):
    pure=sum(costs)
    return dict(physical_steps=len(costs),simulated_sec=simulated,step_wall_sec=pure/1e9,
        step_p50_us=percentile(costs,.5)/1000 if costs else None,
        step_p95_us=percentile(costs,.95)/1000 if costs else None,
        physics_only_rtf=simulated/(pure/1e9) if pure else None,
        controller_sec=controller/1e9,observation_sec=observation/1e9,
        serialization_sec=serialization/1e9,publication_io_sec=publication/1e9,
        intentional_wait_sec=waiting/1e9,windows_display_hz_used=False)


def main():
    # The extra entrypoint exists only in this SSD research copy. Dispatch
    # before any nominal reset/controller write, and refuse mixed CLI modes.
    import sys
    handoff = '--research-control-handoff' in sys.argv[1:]
    observation = '--research-observation-pilot' in sys.argv[1:]
    contact_coobs = '--research-contact-coobs' in sys.argv[1:]
    obspose = '--research-obspose' in sys.argv[1:]
    if handoff or observation or contact_coobs or obspose:
        if sum((handoff, observation, contact_coobs, obspose)) != 1:
            raise SystemExit('RESEARCH_WORKER_MIXED_MODES')
        if obspose:
            from obspose_worker import run
        elif contact_coobs:
            from .research_contact_coobs import run
        elif observation:
            from .research_observation_pilot import run
        else:
            from .research_control_handoff import run

        def original_owner_step(mj, model, data):
            mj.mj_step(model, data)

        def original_owner_reference(backend, model, data, joints, actuators, targets):
            backend._command_arm_joint_positions(model, data, joints, actuators, targets)

        return run(sys.argv[1:], step_engine=original_owner_step,
                   write_reference=original_owner_reference, check_stop_deadline=check_stop_deadline)
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--static-scene',type=Path,required=True)
    parser.add_argument('--static-zip',type=Path,required=True)
    parser.add_argument('--run-id',required=True)
    parser.add_argument('--rounds',type=int,choices=range(1,11),default=1)
    parser.add_argument('--round-sim-sec',type=float,default=4.)
    parser.add_argument('--max-wall-sec',type=float,default=120.)
    parser.add_argument('--idle-planning-delay-ms',type=float,default=0.)
    parser.add_argument('--time-scale',type=float,default=1.)
    parser.add_argument('--pace',action='store_true')
    parser.add_argument('--audit-only',action='store_true')
    parser.add_argument('--profile',choices=PROFILES,default='original')
    parser.add_argument('--opening-m',type=float)
    parser.add_argument('--qualify-stability',action='store_true')
    parser.add_argument('--headless',action='store_true',help='archive-only bounded comparison; never published')
    parser.add_argument('--telemetry-rgbd',action='store_true')
    parser.add_argument('--render-session',type=Path,help='explicit Windows GPU RGB-D data activation')
    parser.add_argument('--pipelined-rgbd',action='store_true')
    parser.add_argument('--process-rgbd',action='store_true')
    parser.add_argument('--task-clock',choices=('wall','physics'),default='wall')
    parser.add_argument('--private-memory-policy',choices=('default','no_thp'),default='default')
    parser.add_argument('--diagnostic-rgbd-hz',type=float)
    parser.add_argument('--nominal-camera-registration',type=Path)
    parser.add_argument('--measured-camera-configuration',type=Path)
    parser.add_argument('--export-sensor-packet',action='store_true')
    parser.add_argument('--record-sensor-stream',action='store_true')
    parser.add_argument('--sensor-fault',type=Path)
    parser.add_argument('--initial-scene',type=Path,help='private, preflighted initial pose; never algorithm input')
    parser.add_argument('--world-object',type=Path)
    parser.add_argument('--initial-checkpoint',type=Path)
    parser.add_argument('--production-graph-config',type=Path)
    parser.add_argument('--gpu-inference-channel',type=Path)
    parser.add_argument('--message-latency-ms',type=float,default=0.)
    parser.add_argument('--initial-target-policy',choices=('original','unique_interior'),default='original')
    parser.add_argument('--candidate-height-policy',choices=('original','palm_clearance'),default='original')
    parser.add_argument('--rgb-search-policy',choices=('original','same_frame_measured_prism'),default='original')
    parser.add_argument('--prediction-budget-stop',action='store_true')
    parser.add_argument('--virtual-execution',action='store_true')
    parser.add_argument('--twin-scene-manifest',type=Path)
    parser.add_argument('--twin-qualification',type=Path)
    parser.add_argument('--closure-phase-qualification',type=Path)
    parser.add_argument('--closure-phase-study',action='store_true')
    parser.add_argument('--closure-finger-tracking-policy',
        choices=('strict','dynamic_closure_measurement_v1'),default='strict',
        help='explicit no-lift closure error measurement; static 1mm qualification remains strict')
    parser.add_argument('--closure-sensor-stress',action='store_true')
    parser.add_argument('--initial-contact-variant',action='store_true')
    parser.add_argument('--contact-validation-order',choices=('original','terminal_first'),default='original')
    parser.add_argument('--feedback-model',choices=('continuous','sdk_encoder'),default='continuous')
    parser.add_argument('--native-moveit-build',type=Path)
    parser.add_argument('--orientation-policy',choices=('original','contact_first'),default='original')
    parser.add_argument('--trajectory-component',type=Path,help='frozen source pregrasp servo component; not task execution')
    parser.add_argument('--motion-stage',type=Path,help='continue a physical stage from a measured immutable checkpoint')
    parser.add_argument('--main-motion-speed-component',type=Path,
        help='headless source-bound SDK motion contrast; no task or hardware authority')
    parser.add_argument('--observation-sensor-continuity',action='store_true')
    parser.add_argument('--complete-task-study',action='store_true')
    parser.add_argument('--observation-task-study',action='store_true')
    parser.add_argument('--observation-sensor-stress',action='store_true')
    parser.add_argument('--pixel-dedup-compute',action='store_true')
    parser.add_argument('--observation-search-process',action='store_true')
    parser.add_argument('--parallel-observation-directions',action='store_true')
    parser.add_argument('--mimic-solver-contrast',action='store_true')
    parser.add_argument('--render-state-baseline',action='store_true',
        help='finite fixed-target state collection for first-render qualification; no task or images')
    parser.add_argument('--graph-thread-switch-ms',type=float,choices=(0,.1,1),default=0)
    parser.add_argument('--graph-direct-pipe',action='store_true')
    parser.add_argument('--graph-ipc-wall-budget-sec',type=float,choices=(3.,30.),default=3.)
    parser.add_argument('--actuation-response-candidate',action='store_true')
    parser.add_argument('--reference-write-barrier-candidate',action='store_true')
    parser.add_argument('--arm-write-barrier-candidate',action='store_true')
    parser.add_argument('--closure-endpoint-handshake-candidate',action='store_true',help='explicit bounded original terminal-state source-step drain; no task success change')
    parser.add_argument('--completion-source-poll-candidate',action='store_true',
        help='qualified isolated completion polling follows actual source-clock window; finite real watchdog retained')
    parser.add_argument('--quiesce-idle-drain-candidate',action='store_true')
    parser.add_argument('--contact-linear-tolerance-candidate',action='store_true')
    parser.add_argument('--post-commit-stationary-candidate',action='store_true')
    parser.add_argument('--contact-geometry-baseline-candidate',action='store_true')
    parser.add_argument('--graph-connection-delivery',action='store_true')
    parser.add_argument('--graph-source-speed-profiles',action='store_true')
    parser.add_argument('--exact-prefix-derivative-proof',action='store_true')
    from . import research_carton_scene
    research_carton_scene.add_arguments(parser)
    from . import research_fixed_fixture
    research_fixed_fixture.add_arguments(parser)
    from . import research_carton_settling
    research_carton_settling.add_arguments(parser)
    args=parser.parse_args()
    research_carton_scene.validate_scope(args)
    fixture_reference=research_fixed_fixture.plan_ref(args)
    research_carton_settling.validate_scope(args)
    from .closure_finger_tracking import validate_scope as validate_closure_finger_tracking
    finger_tracking_policy=validate_closure_finger_tracking(args)
    from .closure_endpoint_handoff import validate_scope as validate_closure_endpoint_handoff
    validate_closure_endpoint_handoff(args)
    from .completion_source_poll import validate_scope as validate_completion_source_poll
    validate_completion_source_poll(args.completion_source_poll_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    if args.main_motion_speed_component:
        from .main_motion_speed_diagnostic import validate_worker_scope
        validate_worker_scope(args)
    from .graph_process import validate_graph_ipc_wall_budget, graph_progress_watchdog_sec
    validate_graph_ipc_wall_budget(args.graph_ipc_wall_budget_sec,
        graph_direct_pipe=args.graph_direct_pipe,
        qualified_phase=bool(args.closure_phase_qualification), task_clock_mode=args.task_clock)
    progress_watchdog_sec=graph_progress_watchdog_sec(args.graph_ipc_wall_budget_sec,
        graph_direct_pipe=args.graph_direct_pipe,
        qualified_phase=bool(args.closure_phase_qualification), task_clock_mode=args.task_clock)
    closing_reserve_sec=closing_reserve(args.process_rgbd,args.max_wall_sec)
    if args.render_session and not (args.telemetry_rgbd and args.closure_phase_study and args.rounds==1):
        raise ValueError('Windows rendering requires explicit single-run isolated closure study')
    if args.pipelined_rgbd and not (args.render_session and args.closure_phase_study
                                  and args.production_graph_config and args.record_sensor_stream):
        raise ValueError('RGB-D pipeline requires recorded isolated GPU closure task')
    if args.process_rgbd and not args.pipelined_rgbd:
        raise ValueError('process RGB-D requires the recorded exposure pipeline')
    if args.task_clock!='wall' and not (args.closure_phase_study and args.production_graph_config
                                       and args.virtual_execution and args.rounds==1):
        raise ValueError('physical task clock requires one explicit independent closure task')
    if args.render_session:
        from .render_channel import load_session
        render=load_session(args.render_session)
        if 'transport_policy' in render and not (args.task_clock=='physics'
                and args.virtual_execution and args.closure_phase_qualification):
            raise ValueError('functional render policy requires qualified virtual physical-time task')
        if render['purpose']!='complete_closure_task':
            raise ValueError('historical rendering cannot authorize the physical task')
    if args.pixel_dedup_compute and not args.production_graph_config:
        raise ValueError('pixel computation contrast requires the isolated task graph')
    if args.observation_search_process and not args.production_graph_config:
        raise ValueError('observation computation process requires isolated task graph')
    if args.parallel_observation_directions and not (args.observation_search_process and args.closure_phase_study):
        raise ValueError('parallel observation directions require explicit isolated closure phase and search process')
    if args.render_state_baseline:
        from .render_physics_history import validate_baseline
        validate_baseline(args)
    if args.mimic_solver_contrast and not ((args.closure_phase_study or args.render_state_baseline or args.main_motion_speed_component)
                                         and args.profile=='mimic_adjacent_implicit'):
        raise ValueError('approved mimic model contrast requires explicit closure phase and fixed A profile')
    if args.exact_prefix_derivative_proof and not args.closure_phase_study:
        raise ValueError('exact prefix proof requires explicit independent closure phase')
    from .graph_thread_schedule import validate as validate_graph_threads
    validate_graph_threads(args.graph_thread_switch_ms,
                           args.closure_phase_study and bool(args.production_graph_config))
    from .actuation_response_candidate import validate_scope
    validate_scope(args.actuation_response_candidate,qualified_phase=bool(args.closure_phase_qualification),
                   virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .reference_write_barrier import validate_scope as validate_reference_write_barrier
    validate_reference_write_barrier(args.reference_write_barrier_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .arm_write_barrier_candidate import validate_scope as validate_arm_write_barrier
    validate_arm_write_barrier(getattr(args,'arm_write_barrier_candidate',False),
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .quiesce_idle_drain_candidate import validate_scope as validate_quiesce_idle_drain
    validate_quiesce_idle_drain(getattr(args,'quiesce_idle_drain_candidate',False),
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .contact_linear_tolerance_candidate import validate_scope as validate_contact_linear_tolerance
    validate_contact_linear_tolerance(args.contact_linear_tolerance_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .post_commit_stationary_candidate import validate_scope as validate_post_commit_stationary
    validate_post_commit_stationary(args.post_commit_stationary_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .contact_geometry_baseline_candidate import validate_scope as validate_contact_geometry_baseline
    validate_contact_geometry_baseline(args.contact_geometry_baseline_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    if args.graph_direct_pipe and not (args.closure_phase_study and args.production_graph_config):
        raise ValueError('direct graph pipe requires isolated closure phase task graph')
    if args.graph_source_speed_profiles and not (args.closure_phase_study and args.production_graph_config and args.virtual_execution):
        raise ValueError('source speed profiles require isolated closure phase execution')
    if args.graph_connection_delivery and not (args.closure_phase_study and args.production_graph_config):
        raise ValueError('independent connections require isolated closure phase task graph')
    if not 0.<=args.message_latency_ms<=1000.:parser.error('message latency must be finite and within 0..1000 ms')
    validate_run_budget(args)
    if args.world_object and not args.main_motion_speed_component and (not args.initial_scene or args.rounds!=1
            or args.initial_checkpoint or args.trajectory_component or args.motion_stage):
        raise ValueError('private object world requires one matching new scene; no historical state owner')
    if args.sensor_fault:
        if not (args.production_graph_config and args.record_sensor_stream):
            raise ValueError('sensor stress requires original graph and both sensor streams')
        from .sensor_fault import validate
        validate(json.loads(args.sensor_fault.read_bytes()))
    if args.initial_checkpoint and (args.initial_scene or args.trajectory_component or args.motion_stage or args.rounds!=1):
        raise ValueError('physical checkpoint requires one session and sole initial-state ownership')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if args.private_memory_policy!='default':
        if not (args.render_session and args.closure_phase_study and args.rounds==1):
            raise ValueError('private memory comparison requires one isolated GPU closure study')
        from .process_memory import configure
        configure(args.private_memory_policy,output)
    if args.production_graph_config:
        from .process_affinity import apply_role
        apply_role('physics',output)
    if args.telemetry_rgbd and not args.render_session:
        from .virtual_rgbd import graphics
        graphics()
    c=prepare(output,args.static_scene,args.static_zip,args.run_id,args.profile,args.opening_m)
    if args.mimic_solver_contrast:
        from .mimic_solver_contrast import install
        install(c,output)
    if args.nominal_camera_registration:
        from .nominal_camera import install
        install(c,args.nominal_camera_registration)
    if args.measured_camera_configuration:
        from .measured_camera import install
        install(c,args.measured_camera_configuration)
    if args.world_object:
        from .world_object import install
        install(c,args.world_object)
    if args.research_carton_scene:
        research_carton_scene.install(c,args.research_carton_scene,args)
    if args.research_fixed_fixture_contract:
        research_fixed_fixture.install(c,args)
    if args.production_graph_config:
        c['manifest']['capture_kind']='isolated_original_task_graph' if args.virtual_execution else 'isolated_production_sensor_planning'
        c['manifest']['initial_target_policy']=args.initial_target_policy
        c['manifest']['candidate_height_policy']=args.candidate_height_policy
        c['manifest']['rgb_search_policy']=args.rgb_search_policy
        c['manifest']['prediction_budget_stop']=args.prediction_budget_stop
        c['manifest']['sensor_fault']=reference(args.sensor_fault) if args.sensor_fault else None
        c['manifest']['view_label']=('A / isolated production task graph / original gates required / outcome not accepted'
            if args.virtual_execution else 'A / production perception and planning / execution adapter unavailable')
    if args.export_sensor_packet and (not args.telemetry_rgbd or not args.nominal_camera_registration or args.rounds!=1):
        raise ValueError('one-round nominal RGB-D input qualification required for sensor export')
    if args.record_sensor_stream and (not args.telemetry_rgbd or not args.nominal_camera_registration or args.rounds!=1):
        raise ValueError('sensor stream requires one round with qualified virtual optics')
    if args.production_graph_config and (not args.telemetry_rgbd or not args.nominal_camera_registration or args.rounds!=1):
        raise ValueError('production sensor graph requires one round and qualified nominal RGB-D')
    if args.native_moveit_build and not args.production_graph_config:
        raise ValueError('native planner requires original production graph')
    if args.virtual_execution and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('virtual execution requires original graph and native planner')
    if args.twin_qualification and args.closure_phase_qualification:
        raise ValueError('one prediction acceptance scope required')
    if bool(args.twin_scene_manifest)!=bool(args.twin_qualification or args.closure_phase_qualification):
        raise ValueError('qualified twin requires both immutable scene and acceptance proof')
    if (args.twin_qualification or args.closure_phase_qualification) and not args.virtual_execution:
        raise ValueError('qualified twin requires explicit virtual execution')
    if args.initial_contact_variant and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('initial contact variant requires original graph and native planner')
    if args.contact_validation_order!='original' and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('validation ordering experiment requires original graph and native planner')
    if args.feedback_model!='continuous' and not (args.virtual_execution or args.main_motion_speed_component):
        raise ValueError('encoder observation experiment requires the explicit virtual execution adapter')
    if args.orientation_policy!='original' and not args.native_moveit_build:
        raise ValueError('explicit candidate orientation experiment requires native planner')
    if args.trajectory_component and ((args.production_graph_config and not args.observation_sensor_continuity) or not args.initial_scene or not args.qualify_stability):
        raise ValueError('trajectory component requires separate initial scene and stability guards; no production graph')
    if args.motion_stage and (args.production_graph_config or args.trajectory_component or args.initial_scene or not args.qualify_stability):
        raise ValueError('checkpoint stage requires its own measured initial state and unchanged stability guards')
    mj,np,model,backend=(c[k] for k in ('mj','np','model','backend'))
    data=mj.MjData(model)
    def body(name):return mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,name)
    target=c['target_id'];support=body('detected_support');palm=body('Link6')
    initial_scene=json.loads(args.initial_scene.read_text()) if args.initial_scene else None
    if initial_scene:
        from .world_object import require_scene_binding
        require_scene_binding(initial_scene,args.world_object)
        if not initial_scene.get('center_and_visibility_preflight_passed') or initial_scene.get('grasp_executed'):
            raise ValueError('expected preflighted private scene, not a grasp result')
        q=np.asarray(initial_scene['initial_arm_joint_positions_rad'],float)
        object_state=np.asarray(initial_scene['private_object_position_m']+initial_scene['private_object_quaternion_wxyz'],float)
        if (q.shape!=(6,) or object_state.shape!=(7,) or not np.isfinite(q).all() or not np.isfinite(object_state).all()
                or abs(float(np.linalg.norm(object_state[3:]))-1)>1e-8):
            raise ValueError('invalid scene initialization')
        limits=model.jnt_range[c['joints'][:6]]
        if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):raise ValueError('initial scene joint limit')
        c['targets'][:6]=q
    component=None
    if args.main_motion_speed_component:
        from .main_motion_speed_diagnostic import MainMotionSpeedDiagnostic
        component=MainMotionSpeedDiagnostic(args.main_motion_speed_component,c,args.round_sim_sec)
        # The isolated process also closes on startup/evaluation exceptions.
        # Normal shutdown below records close failures before sealing results.
        import atexit
        atexit.register(component.close)
        c['manifest']['main_motion_speed_component']=reference(args.main_motion_speed_component)
        c['manifest']['view_label']='A simulated higher-limit main-motion tracking component; not complete task'
        c['manifest']['initialization_scope']='restore exact recorded integration state once; new-session time=0'
    if args.trajectory_component:
        from .trajectory_component import TrajectoryComponent, motion_contact_failure
        kind=json.loads(args.trajectory_component.read_bytes()).get('kind')
        if kind=='historical_observation_controller_component':
            from .historical_observation_component import HistoricalObservationComponent
            horizon=(json.loads(args.trajectory_component.read_bytes())['required_sim_sec']
                     if args.observation_sensor_continuity else args.round_sim_sec)
            component=HistoricalObservationComponent(args.trajectory_component,c,args.initial_scene,horizon)
            c['manifest']['view_label']='A historical observation trajectory / real mj_step / full task not executed'
        else:
            component=TrajectoryComponent(args.trajectory_component,c,args.initial_scene,args.round_sim_sec)
            c['manifest']['view_label']='A source-planned pregrasp trajectory / real mj_step / autonomous grasp not executed'
        c['manifest']['trajectory_component']=reference(args.trajectory_component)
    if args.motion_stage:
        from .motion_stage_component import MotionStage
        from .trajectory_component import motion_contact_failure
        stage_type=json.loads(args.motion_stage.read_bytes()).get('kind')
        if stage_type=='source_fixed_close_component':
            from .close_stage_component import CloseStage
            component=CloseStage(args.motion_stage,c,args.round_sim_sec)
        elif stage_type=='recorded_control_hold_diagnostic':
            from .checkpoint_hold_diagnostic import CheckpointHold
            component=CheckpointHold(args.motion_stage,c,args.round_sim_sec)
        else:component=MotionStage(args.motion_stage,c,args.round_sim_sec)
        c['manifest']['view_label']='A real physical stage continuation / mj_step / complete task not yet validated'
        c['manifest']['motion_stage']=reference(args.motion_stage)
        c['manifest']['initialization_scope']='restore previous real physical checkpoint; preserve all state except new-session time=0'
    initializer=None
    if args.initial_checkpoint:
        from .physical_checkpoint import PhysicalCheckpoint
        initializer=PhysicalCheckpoint(args.initial_checkpoint,c,output)
        c['manifest']['physical_initial_checkpoint']=reference(output/'physical_initial_checkpoint.json')
        c['manifest']['view_label']='A actual observation endpoint / new sensor and planning session / full task not accepted'
    initial_targets=c['targets'].copy()
    fingers=[body('Link7'),body('Link8')]
    meshes=[]
    for finger in fingers:
        pieces=[]
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g])!=finger or (not model.geom_contype[g] and not model.geom_conaffinity[g]):continue
            m=int(model.geom_dataid[g])
            if int(model.geom_type[g])!=int(mj.mjtGeom.mjGEOM_MESH):raise ValueError('expected original A finger collision mesh')
            a=int(model.mesh_vertadr[m]);n=int(model.mesh_vertnum[m])
            pieces.append((g,model.mesh_vert[a:a+n].copy()))
        if not pieces:raise ValueError('missing A finger collision mesh')
        meshes.append(pieces)
    aperture_cache=None
    def aperture():
        if aperture_cache is not None:return aperture_cache.measure(data)
        axis=data.xmat[palm].reshape(3,3)[:,1]
        projections=[]
        for pieces in meshes:
            projections.append(np.concatenate([(vertices@data.geom_xmat[g].reshape(3,3).T+data.geom_xpos[g])@axis for g,vertices in pieces]))
        return float(projections[0].min()-projections[1].max())
    def reset():
        mj.mj_resetData(model,data)
        c['targets'][:]=initial_targets
        if initializer:
            initializer.restore(data)
        elif component and hasattr(component,'restore'):
            component.restore(data)
            if hasattr(component,'reset_evidence'):component.reset_evidence()
        else:
            for joint,value in zip(c['joints'],c['targets']):data.qpos[model.jnt_qposadr[joint]]=value
            if initial_scene:
                j=mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,'diagnostic_target_free')
                a=int(model.jnt_qposadr[j]);data.qpos[a:a+7]=object_state
        backend._command_arm_joint_positions(model,data,c['joints'],c['actuators'],c['targets'])
        mj.mj_forward(model,data)
    def capture(sequence,cycle,phase,mode,steps):
        state=np.empty(c['manifest']['state_size']);mj.mj_getState(model,data,state,c['spec'])
        if not np.isfinite(state).all():raise ValueError('NONFINITE_STATE')
        return dict(schema=1,run_id=args.run_id,model_sha256=c['manifest']['model_sha256'],
            state=state.tolist(),sequence=sequence,cycle=cycle,phase=phase,
            simulation_time_sec=float(data.time),contact_count=int(data.ncon),mode=mode,
            producer_monotonic_ns=time.monotonic_ns(),producer_utc_ns=time.time_ns(),
            real_mj_step_calls=steps,hardware_connected=False)
    def contacts():
        result=[]
        for i in range(data.ncon):
            ct=data.contact[i];first=int(model.geom_bodyid[ct.geom1]);second=int(model.geom_bodyid[ct.geom2])
            force=np.empty(6);mj.mj_contactForce(model,data,i,force)
            result.append(dict(body1=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,first) or 'world',
                body2=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,second) or 'world',
                geom1=int(ct.geom1),geom2=int(ct.geom2),distance_m=float(ct.dist),
                position_m=ct.pos.tolist(),normal_contact_frame=ct.frame[:3].tolist(),
                force_torque_contact_frame=force.tolist(),normal_force_n=float(force[0]),
                target_support=({first,second}=={target,support}),
                target_finger=target in (first,second) and any(f in (first,second) for f in fingers)))
        return result
    reset()
    from .cad_aperture import CadAperture
    aperture_cache=CadAperture(mj,np,model,palm,fingers,meshes,data)
    if args.research_carton_settling_policy or args.research_carton_settled_initial:
        from .trajectory_component import motion_contact_failure
        if args.research_carton_settling_policy:
            return research_carton_settling.prepare(
                c,data,args,contacts,aperture,motion_contact_failure,check_stop_deadline)
        return research_carton_settling.reconstruct(c,args,contacts,aperture,motion_contact_failure,data)
    if args.research_carton_scene:
        from .trajectory_component import motion_contact_failure
        initial_evidence=research_carton_scene.check_initial(
            c,data,contacts(),aperture(),motion_contact_failure,args)
        if args.research_fixed_fixture_contract:
            fixture_rows=research_fixed_fixture.validate_static_geometry(c,data)
            write_new(output/'fixed_fixture_state.json',dict(geometry=fixture_rows,model_sha256=c['manifest']['model_sha256']))
            if not args.audit_only:
                c['manifest']['research_carton_admission']=research_fixed_fixture.verify_admission(args,c,initial_evidence)
        elif not args.audit_only:
            c['manifest']['research_carton_admission']=research_carton_scene.check_live_admission(
                args.research_carton_admission,reference(c['scene']/'model.xml'),
                args.research_carton_scene,args.initial_scene,initial_evidence,args.opening_m)
    write_new(output/'aperture_projection_contract.json',dict(
        method='exact_mesh_support_projection',prismatic_cache=aperture_cache.cached,
        source=reference(Path(__file__).with_name('cad_aperture.py')),
        model=reference(c['scene']/'model.xml'),physical_geometry_changed=False,
        fallback='original full mesh vertices when relative rotations are possible'))
    from .live_telemetry import CameraTelemetry, joint_rows, task_status
    from .monitor_contract import observation_decision, physical_fidelity
    from .monitor_evidence import recorded_decision, completed_stage_status
    # Diagnostic display has no algorithm consumer. Accelerated playback must
    # not multiply expensive software renders by the simulation clock ratio.
    # Production sensor cadence below is always taken from its frozen config.
    if args.diagnostic_rgbd_hz is not None and (args.production_graph_config or not args.telemetry_rgbd):
        raise ValueError('diagnostic RGB-D cadence requires display-only telemetry')
    parameters=None
    if args.production_graph_config:
        parameters=json.loads(args.production_graph_config.read_bytes())['parameters']
    sensor_hz=sensor_capture_hz(parameters,time_scale=args.time_scale,diagnostic_hz=args.diagnostic_rgbd_hz)
    camera_factory=CameraTelemetry
    if args.process_rgbd:
        from .sensor_process import SensorProcess
        camera_factory=SensorProcess
    camera=camera_factory(c,output,sample_hz=sensor_hz,
        record_sensor_stream=args.record_sensor_stream,sensor_fault=args.sensor_fault,
        render_session=args.render_session) if args.telemetry_rgbd else None
    if args.pipelined_rgbd:
        from .pipelined_rgbd import PipelinedCamera
        camera=PipelinedCamera(camera)
    graph=None
    closure_checks=None
    if args.closure_phase_qualification:
        from .closure_world_evidence import ClosureWorldChecks
        closure_checks=ClosureWorldChecks(c['engine'],np)
    decision=recorded_decision(args.trajectory_component or args.motion_stage)
    fidelity=physical_fidelity(c)
    write_new(output/'monitor_evidence.json',dict(observation_decision=decision,physical_fidelity=fidelity))
    def displayed_task(phase,rgbd=None):
        if graph:
            status=graph.status()
            if args.sensor_fault:
                status['sensor_fault']=camera.fault.config
                status['summary']+='；传感压力测试：显示为理想渲染，算法深度已加未校准噪声/缺测，原始与派生帧分别保存'
            if args.observation_sensor_continuity:
                status['summary']='记录补视轨迹真实运动＋原感知连续处理；保持同一目标身份，未执行完整自主任务'
                status['recorded_motion_phase']=component.phase
                status['movement_owner']='historical_observation_component'
                status['autonomous_grasp_started']=False
            return status
        if component:
            status=component.status(phase)
            if args.time_scale!=1.:
                status['summary']+='；显示按 %g 倍仿真时钟推进，物理步长不变。'%args.time_scale
            return status
        status=task_status(phase,nominal_camera=bool(c.get('nominal_camera')),
            camera_accepted=bool(rgbd and rgbd.get('sensor_accepted_for_algorithm')))
        if c.get('measured_camera'):
            for stage in status['stages']:
                if stage['id']=='sensor':stage['label']='实测安装姿态／理想 RGB-D 检查'
            status['blockers'][0]='已绑定历史实测安装姿态；镜头、深度噪声与当前安装精度尚未实机复验'
        return status
    def telemetry(state):
        state=dict(state)
        state['pacing']=dict(time_scale=args.time_scale,physics_timestep_sec=float(model.opt.timestep),
            scope='intentional wait only; simulation clock and measured states are unchanged')
        if args.research_carton_scene:
            c['research_capture_physical_step']=state['real_mj_step_calls']
        rgbd=camera.update(data,state['cycle'],state['sequence']) if camera else None
        state['telemetry']=dict(schema=1,joints=joint_rows(c,data),
            task=displayed_task(state['phase'],rgbd),rgbd=rgbd,physical_fidelity=fidelity,
            observation_decision=(observation_decision(getattr(graph,'latest_observation_preflight',None),
                current=True,source='current isolated production sensor graph') if graph else decision))
        return state
    config=dict(schema=1,seed=20261104,round_sim_sec=args.round_sim_sec,planned_rounds=args.rounds,
        render_state_baseline=args.render_state_baseline,
        profile=args.profile,opening_request_m=args.opening_m,headless=args.headless,
        telemetry_rgbd=args.telemetry_rgbd,diagnostic_rgbd_hz=args.diagnostic_rgbd_hz,
        render_session=reference(args.render_session) if args.render_session else None,
        pipelined_rgbd=args.pipelined_rgbd,
        process_rgbd=args.process_rgbd,
        task_clock=args.task_clock,
        closure_finger_tracking_policy=finger_tracking_policy,
        private_memory_policy=args.private_memory_policy,
        sensor_capture_hz=sensor_hz if camera else None,
        sensor_cadence_source=('frozen /camera/publish_fps; independent of display cadence'
            if args.production_graph_config else 'explicit diagnostic-only sampling; Windows renders from real states independently'
            if args.diagnostic_rgbd_hz is not None else '2Hz target wall diagnostic display / time scale' if args.time_scale!=1.
            else '5Hz diagnostic display'),
        nominal_camera_registration=reference(args.nominal_camera_registration) if args.nominal_camera_registration else None,
        measured_camera_configuration=reference(args.measured_camera_configuration) if args.measured_camera_configuration else None,
        export_sensor_packet=args.export_sensor_packet,
        record_sensor_stream=args.record_sensor_stream,
        sensor_fault=reference(args.sensor_fault) if args.sensor_fault else None,
        observation_sensor_continuity=args.observation_sensor_continuity,
        observation_task_study=args.observation_task_study,
        observation_sensor_stress=args.observation_sensor_stress,
        world_object=reference(args.world_object) if args.world_object else None,
        **research_carton_scene.plan_refs(args),
        **fixture_reference,
        private_initial_scene=reference(args.initial_scene) if args.initial_scene else None,
        initial_checkpoint=reference(args.initial_checkpoint) if args.initial_checkpoint else None,
        production_graph_config=reference(args.production_graph_config) if args.production_graph_config else None,
        gpu_inference_channel=reference(args.gpu_inference_channel) if args.gpu_inference_channel else None,
        native_moveit_build=reference(args.native_moveit_build) if args.native_moveit_build else None,
        orientation_policy=args.orientation_policy,
        trajectory_component=reference(args.trajectory_component) if args.trajectory_component else None,
        motion_stage=reference(args.motion_stage) if args.motion_stage else None,
        main_motion_speed_component=reference(args.main_motion_speed_component) if args.main_motion_speed_component else None,
        qualification_enabled=args.qualify_stability,
        engineering_stability_criteria=dict(max_arm_speed_rad_s=1.,max_arm_error_rad=.05,
            max_finger_error_m=.001,max_mimic_residual_m=.0005,final_arm_speed_rad_s=.01,
            target_support_fraction=1.,minimum_simulated_sec=4.,
            scope='component engineering qualification, not hardware calibration or grasp success'),
        max_wall_sec=args.max_wall_sec,pace=args.pace,time_scale=args.time_scale,publication_hz=25.,
        wall_budget=dict(total_sec=args.max_wall_sec,
            closing_reserve_sec=closing_reserve_sec if args.process_rgbd or not args.headless else 0.,
            physical_window_sec=args.max_wall_sec-(closing_reserve_sec if args.process_rgbd or not args.headless else 0.)),
        idle_planning_delay_ms=args.idle_planning_delay_ms,pixel_dedup_compute=args.pixel_dedup_compute,
        observation_search_process=args.observation_search_process,
        parallel_observation_directions=args.parallel_observation_directions,
        mimic_solver_contrast=args.mimic_solver_contrast,
        exact_prefix_derivative_proof=args.exact_prefix_derivative_proof,
        graph_thread_switch_ms=args.graph_thread_switch_ms,
        graph_direct_pipe=args.graph_direct_pipe,
        graph_ipc_wall_budget_sec=args.graph_ipc_wall_budget_sec,
        physical_progress_watchdog_sec=progress_watchdog_sec,
        actuation_response_candidate=args.actuation_response_candidate,
        reference_write_barrier_candidate=args.reference_write_barrier_candidate,
        arm_write_barrier_candidate=getattr(args,'arm_write_barrier_candidate',False),
        quiesce_idle_drain_candidate=getattr(args,'quiesce_idle_drain_candidate',False),
        closure_endpoint_handshake_candidate=getattr(args,'closure_endpoint_handshake_candidate',False),
        completion_source_poll_candidate=args.completion_source_poll_candidate,
        contact_geometry_baseline_candidate=args.contact_geometry_baseline_candidate,
        post_commit_stationary_candidate=args.post_commit_stationary_candidate,
        contact_linear_tolerance_candidate=args.contact_linear_tolerance_candidate,
        graph_connection_delivery=args.graph_connection_delivery,
        graph_source_speed_profiles=args.graph_source_speed_profiles,
        idle_planning_scope='real CPU yield only before motion request, with initialized targets unchanged; all physical steps and sensor cadence preserved',
        publication_clock='simulation seconds; measured states only',
        controller=('production spline sampling to unchanged bounded _command_arm_joint_positions; no qpos writes after reset'
                    if component else 'unchanged _command_arm_joint_positions; persistent bounded targets; no qpos writes after reset'),
        initial_qpos=data.qpos.tolist(),initial_qvel=data.qvel.tolist(),initial_ctrl=data.ctrl.tolist(),
        initial_aperture_m=aperture(),criteria=dict(success=None,success_evaluation='not_evaluated',
            physical_stability='measure pose/velocity/support; no calibrated acceptance threshold',
            grasp='BLOCKED',closure='BLOCKED',lift='BLOCKED',hold='arm-servo/gravity baseline only',
            stop_on=['nonfinite state','MuJoCo BADQPOS/BADQVEL/BADQACC','simulation clock reset',
                'actuator control/force range violation','original joint range violation',
                'actual aperture > 50mm','support or applied external force mutation','step wall > 2s',
                'wall budget or operator stop'],
            max_gripper_aperture_m=.05,float_comparison_epsilon=1e-9),
        grasp_blockers=BLOCKERS,model=reference(c['scene']/'model.xml'),source=reference(Path(__file__)),
        frozen_source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']))
    config['monitor_evidence']=reference(output/'monitor_evidence.json')
    config.update(virtual_execution=args.virtual_execution,initial_contact_variant=args.initial_contact_variant,
        initial_target_policy=args.initial_target_policy,
        candidate_height_policy=args.candidate_height_policy,
        rgb_search_policy=args.rgb_search_policy,
        prediction_budget_stop=args.prediction_budget_stop,
        contact_validation_order=args.contact_validation_order,
        feedback_model=args.feedback_model,
        twin_scene_manifest=reference(args.twin_scene_manifest) if args.twin_scene_manifest else None,
        twin_qualification=reference(args.twin_qualification) if args.twin_qualification else None,
        closure_phase_qualification=reference(args.closure_phase_qualification) if args.closure_phase_qualification else None,
        closure_phase_study=args.closure_phase_study,
        closure_sensor_stress=args.closure_sensor_stress)
    write_new(output/'configuration_criteria.json',config)
    initial=telemetry(capture(0,0,'initialized','between_live_cycles',0))
    if args.research_carton_scene and camera.packet is None:
        raise ValueError('RESEARCH_CARTON_ORIGINAL_OPTICS_ADMISSION_FAILED')
    if args.production_graph_config:
        from .graph_process import GraphProcess
        # Retain the previous parent's OpenCV scheduling while moving the
        # original task graph out of this physics/rendering process.
        import cv2
        cv2.setNumThreads(1)
        if camera.packet is None:raise ValueError('nominal camera failed sensor admission')
        arrays,meta=camera.packet
        phase_signature=None
        if args.closure_phase_qualification:
            from .closure_phase import robot_signature
            phase_signature=robot_signature(c['scene'],{n:h for n,h in c['manifest']['files'].items() if n.startswith('assets/')})
        graph=GraphProcess(args.production_graph_config,output/'production_graph',meta,arrays,c['manifest']['model_sha256'],
            task_clock_mode=args.task_clock,
            native_build=args.native_moveit_build,orientation_policy=args.orientation_policy,
            virtual_execution=args.virtual_execution,initial_targets=c['targets'].copy(),timestep_sec=float(model.opt.timestep),
            twin_scene_manifest=args.twin_scene_manifest,twin_qualification=args.twin_qualification,
            closure_phase_qualification=args.closure_phase_qualification,phase_robot_signature=phase_signature,
            initial_contact_variant=args.initial_contact_variant,contact_validation_order=args.contact_validation_order,
            feedback_model=args.feedback_model,
            initial_target_policy=args.initial_target_policy,
            candidate_height_policy=args.candidate_height_policy,
            rgb_search_policy=args.rgb_search_policy,
            gpu_inference_channel=args.gpu_inference_channel,
            message_latency_ms=args.message_latency_ms,
            prediction_budget_stop=args.prediction_budget_stop,
            pixel_dedup_compute=args.pixel_dedup_compute,
            observation_search_process=args.observation_search_process,
            parallel_observation_directions=args.parallel_observation_directions,
            exact_prefix_derivative_proof=args.exact_prefix_derivative_proof,
            graph_thread_switch_ms=args.graph_thread_switch_ms,
            graph_direct_pipe=args.graph_direct_pipe,
            graph_ipc_wall_budget_sec=args.graph_ipc_wall_budget_sec,
            actuation_response_candidate=args.actuation_response_candidate,
            reference_write_barrier_candidate=args.reference_write_barrier_candidate,
            arm_write_barrier_candidate=getattr(args,'arm_write_barrier_candidate',False),
            quiesce_idle_drain_candidate=getattr(args,'quiesce_idle_drain_candidate',False),
        closure_endpoint_handshake_candidate=getattr(args,'closure_endpoint_handshake_candidate',False),
        completion_source_poll_candidate=args.completion_source_poll_candidate,
            contact_geometry_baseline_candidate=args.contact_geometry_baseline_candidate,
            post_commit_stationary_candidate=args.post_commit_stationary_candidate,
        contact_linear_tolerance_candidate=args.contact_linear_tolerance_candidate,
            graph_connection_delivery=args.graph_connection_delivery,
        graph_source_speed_profiles=args.graph_source_speed_profiles,
            planning_after_sim_sec=component.config['required_sim_sec'] if args.observation_sensor_continuity else 0.)
        initial['telemetry']['task']=graph.status()
    write_new(c['scene']/'frames.json',[initial])
    c['manifest']['files']['frames.json']=reference(c['scene']/'frames.json')['sha256']
    c['manifest']['configuration_criteria']=reference(output/'configuration_criteria.json')
    write_new(c['scene']/'manifest.json',c['manifest']);atomic_json(output/'latest.json',initial)
    write_new(output/'publication_ready.json',dict(run_id=args.run_id,manifest=reference(c['scene']/'manifest.json')))
    if args.audit_only:
        write_new(output/'audit_result.json',dict(layout=[model.nq,model.nv,model.nu],
            actual_initial_aperture_m=aperture(),target_free=True,initial_contacts=contacts(),
            actuators_within_bounds=bool(np.all(data.ctrl>=model.actuator_ctrlrange[:,0]) and np.all(data.ctrl<=model.actuator_ctrlrange[:,1])),real_mj_step_calls=0))
        return 0
    barrier=time.monotonic();barrier_deadline=barrier+30.
    while not args.headless and not (output/'measurement_release.json').exists():
        if (output/'display_stop.json').exists():raise InterruptedError('stopped before physics release')
        if time.monotonic()>barrier_deadline:raise TimeoutError('publication barrier timed out')
        time.sleep(.02)
    release=(headless_release(args.run_id,args.max_wall_sec,args.process_rgbd,time.monotonic_ns())
             if args.headless else json.loads((output/'measurement_release.json').read_text()))
    if release.get('run_id')!=args.run_id:raise ValueError('release identity mismatch')
    barrier_wait=time.monotonic()-barrier
    start=time.monotonic();deadline=min(start+args.max_wall_sec,release['deadline_monotonic_ns']/1e9)
    sequence=0;total_steps=0;rounds=[]
    all_events=(output/'events.jsonl').open('x',buffering=1)
    def event(name,**fields):
        row=dict(event=name,run_id=args.run_id,utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**fields)
        all_events.write(json.dumps(row,allow_nan=False)+'\n');return row
    event('physics_started',configuration=reference(output/'configuration_criteria.json'))
    last=initial
    for cycle in range(args.rounds):
        if time.monotonic()>=deadline or (output/'display_stop.json').exists():break
        directory=output/('round_%02d'%cycle);directory.mkdir();reset()
        if args.research_carton_scene:
            research_carton_scene.require_stationary_contact(contacts(),motion_contact_failure)
            if not np.array_equal(data.qpos,initial_evidence['initial_qpos']):
                raise ValueError('RESEARCH_CARTON_RESET_CHANGED_QUALIFIED_STATE')
        write_new(directory/'configuration_criteria.json',config)
        event_log=(directory/'events.jsonl').open('x',buffering=1)
        def round_event(name,**fields):event_log.write(json.dumps(event(name,cycle=cycle,**fields))+'\n')
        trace=(directory/'trajectory.jsonl').open('x',buffering=1)
        round_event('round_reset',qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),ctrl=data.ctrl.tolist())
        mocap_pos=data.mocap_pos.copy();mocap_quat=data.mocap_quat.copy()
        costs=[];simulated=0.;controller=observation=serialization=publication=waiting=0
        idle_wait_ns=0;idle_wait_calls=0
        from .idle_planning_schedule import idle_delay_seconds,initial_targets_match
        graph_ns=0;next_progress_wall=0.
        began=time.monotonic();next_publish=0.;max_error=0.;minimum_height=maximum_height=float(data.xpos[target,2])
        max_arm_speed=max_arm_error=max_finger_error=max_mimic_residual=0.
        arm_min=np.array([data.qpos[model.jnt_qposadr[j]] for j in c['joints'][:6]]);arm_max=arm_min.copy()
        termination='completed';error=None;last_measurement=None;support_samples=0;first_stamp=time.time_ns()
        finger_tracking=None
        if finger_tracking_policy!='strict':
            from .closure_finger_tracking import Tracking
            finger_tracking=Tracking(timestep_sec=float(model.opt.timestep),
                limit_m=config['engineering_stability_criteria']['max_finger_error_m'])
        try:
            while data.time+1e-12<args.round_sim_sec:
                check_stop_deadline(output,args.run_id,deadline)
                tick=time.perf_counter_ns();before_q=data.qpos.copy();before_v=data.qvel.copy()
                if component:
                    command_values=component.command(float(data.time));c['targets'][:len(command_values)]=command_values
                if graph:
                    if args.closure_phase_qualification and graph.phase()=='LIFT_OBJECT':
                        raise RuntimeError('SIMULATION_PHASE_LIFT_FORBIDDEN')
                    command_values=graph.next_command(float(data.time),total_steps)
                    check_stop_deadline(output,args.run_id,deadline)
                    if command_values is not None:
                        values=np.asarray(command_values,dtype=float)
                        if values.shape!=c['targets'].shape or not np.isfinite(values).all():
                            raise RuntimeError('VIRTUAL_COMMAND_SHAPE_OR_FINITE_VALUE')
                        c['targets'][:]=values
                backend._command_arm_joint_positions(model,data,c['joints'],c['actuators'],c['targets'])
                if not np.array_equal(before_q,data.qpos) or not np.array_equal(before_v,data.qvel):raise RuntimeError('CONTROLLER_REWROTE_DYNAMIC_STATE')
                if (not np.isfinite(data.ctrl).all() or np.any(data.ctrl<model.actuator_ctrlrange[:,0]) or np.any(data.ctrl>model.actuator_ctrlrange[:,1])):raise RuntimeError('CONTROL_LIMIT')
                if args.main_motion_speed_component:
                    component.after_write(data.ctrl[c['actuators']].copy(),float(data.time),total_steps)
                    check_stop_deadline(output,args.run_id,deadline)
                if graph:
                    graph.commit_written(data.ctrl[c['actuators']].copy(),float(data.time),total_steps)
                    check_stop_deadline(output,args.run_id,deadline)
                controller+=time.perf_counter_ns()-tick
                before=float(data.time);tick=time.perf_counter_ns();mj.mj_step(model,data);cost=time.perf_counter_ns()-tick
                costs.append(cost);total_steps+=1;simulated+=float(data.time)-before
                tick=time.perf_counter_ns()
                warnings=backend._numerical_instability_events(data)
                if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                    np.savez(directory/'nonfinite_state.npz',qpos=data.qpos,qvel=data.qvel,qacc=data.qacc,ctrl=data.ctrl)
                    raise RuntimeError('NONFINITE_STATE')
                mj.mj_forward(model,data)
                pairs=contacts();gap=aperture();height=float(data.xpos[target,2]);supported=any(p['target_support'] and p['normal_force_n']>0 for p in pairs)
                support_samples+=int(supported);minimum_height=min(minimum_height,height);maximum_height=max(maximum_height,height)
                q=np.array([data.qpos[model.jnt_qposadr[j]] for j in c['joints']]);max_error=max(max_error,float(np.max(np.abs(q-c['targets']))))
                arm_min=np.minimum(arm_min,q[:6]);arm_max=np.maximum(arm_max,q[:6])
                velocity=np.empty(6);mj.mj_objectVelocity(model,data,mj.mjtObj.mjOBJ_BODY,target,velocity,0)
                last_measurement=dict(joint_qpos=q.tolist(),joint_qvel=[float(data.qvel[model.jnt_dofadr[j]]) for j in c['joints']],
                    ctrl=data.ctrl.tolist(),actuator_force=data.actuator_force.tolist(),target_position_m=data.xpos[target].tolist(),
                    target_quaternion_wxyz=data.xquat[target].tolist(),target_height_m=height,target_velocity_rot_lin=velocity.tolist(),
                    aperture_m=gap,contact_pairs=pairs,support_contact=supported,slip=None,numerical_warnings=warnings,
                    commanded_velocity_rad_s=component.velocity.tolist() if component else None)
                stage_contact_failure=(component.observe(last_measurement,data) if component and hasattr(component,'observe') else None)
                arm_speed=max(abs(v) for v in last_measurement['joint_qvel'][:6])
                arm_error=float(np.max(np.abs(q[:6]-c['targets'][:6])))
                finger_error=float(np.max(np.abs(q[6:]-c['targets'][6:])))
                mimic_residual=abs(float(q[-2]+q[-1]))
                max_arm_speed=max(max_arm_speed,arm_speed);max_arm_error=max(max_arm_error,arm_error)
                max_finger_error=max(max_finger_error,finger_error);max_mimic_residual=max(max_mimic_residual,mimic_residual)
                current=capture(sequence+1,cycle,graph.phase() if graph else component.phase if component else 'gravity_hold','live_mj_step',total_steps)
                # Preserve original warning/clock first-failure priority. A
                # rejecting step without an annotation is explicitly partial.
                if finger_tracking is not None and not warnings and float(data.time)>before:
                    last_measurement['closure_finger_tracking']=finger_tracking.observe(
                        step=total_steps,simulation_time_sec=float(data.time),
                        phase=current['phase'],error_m=finger_error)
                observation+=time.perf_counter_ns()-tick
                tick=time.perf_counter_ns();raw=json.dumps(dict(**current,round_step=len(costs),mj_step_wall_ns=cost,measurement=last_measurement),allow_nan=False,separators=(',',':'))+'\n'
                serialization+=time.perf_counter_ns()-tick;tick=time.perf_counter_ns();trace.write(raw)
                publication+=time.perf_counter_ns()-tick
                # The 5s watchdog needs genuine progress, not a disk rewrite
                # after every 2ms physical step. Capture actual state at 20Hz
                # wall cadence; keep every step in the raw trajectory.
                progress_now=time.monotonic()
                if progress_now>=next_progress_wall:
                    ser,io=timed_atomic(output/'progress.json',dict(real_steps=total_steps,monotonic_ns=time.monotonic_ns(),simulation_time_sec=float(data.time)))
                    serialization+=ser;publication+=io;next_progress_wall=progress_now+.05
                failure=None
                if warnings:failure='MUJOCO_NUMERICAL_INSTABILITY'
                elif float(data.time)<=before:failure='SIMULATION_CLOCK_RESET'
                elif cost>2_000_000_000:failure='STEP_WATCHDOG'
                elif gap>.05+1e-9:failure='PHYSICAL_APERTURE_LIMIT'
                elif np.any(q<model.jnt_range[c['joints'],0]-1e-9) or np.any(q>model.jnt_range[c['joints'],1]+1e-9):failure='PHYSICAL_JOINT_LIMIT'
                elif np.any(data.actuator_force<model.actuator_forcerange[:,0]-1e-9) or np.any(data.actuator_force>model.actuator_forcerange[:,1]+1e-9):failure='ACTUATOR_FORCE_LIMIT'
                elif not np.array_equal(mocap_pos,data.mocap_pos) or not np.array_equal(mocap_quat,data.mocap_quat) or np.any(data.xfrc_applied) or np.any(data.qfrc_applied):failure='FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'
                elif args.qualify_stability:
                    limits=config['engineering_stability_criteria']
                    if arm_speed>limits['max_arm_speed_rad_s']:failure='ARM_SPEED_DIVERGENCE'
                    elif arm_error>limits['max_arm_error_rad']:failure='ARM_TRACKING_ERROR'
                    elif (finger_error>limits['max_finger_error_m']
                            and (finger_tracking is None or not finger_tracking.last['measurement_only'])):
                        failure='FINGER_TRACKING_ERROR'
                    elif mimic_residual>limits['max_mimic_residual_m']:failure='FINGER_MIMIC_RESIDUAL'
                if not failure and args.research_carton_scene:
                    failure=motion_contact_failure(pairs)
                    if not failure and not supported:
                        failure='RESEARCH_CARTON_TARGET_SUPPORT_LOST'
                if not failure and component:
                    failure=stage_contact_failure if hasattr(component,'observe') else motion_contact_failure(pairs)
                if closure_checks is not None:
                    # Opt-in measurements and world checks use this exact row's phase.
                    phase_failure=closure_checks.observe(last_measurement,-data.xmat[palm].reshape(3,3)[:,1].copy(),
                        current['phase'] if finger_tracking is not None else graph.phase())
                    if not failure:failure=phase_failure
                if graph:
                    # Algorithm input is sampled at the frozen camera rate,
                    # independently of the 25Hz display publication schedule.
                    camera.update(data,cycle,sequence)
                if float(data.time)+1e-12>=next_publish or failure:
                    sequence+=1;current['sequence']=sequence;last=telemetry(current)
                    ser,io=timed_atomic(output/'latest.json',last);serialization+=ser;publication+=io
                    next_publish=float(data.time)+.04
                if failure:raise RuntimeError(failure)
                if args.main_motion_speed_component:
                    component.after_step(last_measurement,data,total_steps)
                if graph:
                    tick=time.perf_counter_ns()
                    graph.update(last_measurement['joint_qpos'],last_measurement['joint_qvel'],
                        float(data.time),total_steps,data.ctrl.copy(),camera.packet,command_sim_time=before,
                        physical_aperture_m=last_measurement['aperture_m'])
                    graph_ns+=time.perf_counter_ns()-tick
                if args.idle_planning_delay_ms and graph:
                    delay=idle_delay_seconds(args.idle_planning_delay_ms,graph.snapshot,
                        initial_targets_unchanged=initial_targets_match(c['targets'],initial_targets))
                    if delay:
                        tick=time.perf_counter_ns();time.sleep(delay)
                        cost=time.perf_counter_ns()-tick;waiting+=cost;idle_wait_ns+=cost;idle_wait_calls+=1
                if args.pace:
                    delay=pacing_delay(began,float(data.time),time.monotonic(),args.time_scale)
                    if delay>0:
                        tick=time.perf_counter_ns();time.sleep(delay);waiting+=time.perf_counter_ns()-tick
        except BaseException as exc:
            termination=str(exc);error=dict(type=type(exc).__name__,message=str(exc))
            round_event('round_stopped',termination=termination,error=error)
        finally:
            if termination!='completed' or cycle+1>=args.rounds:
                publish_stepping_finished(output,dict(kind='mujoco_physical_stepping_finished',
                    run_id=args.run_id,real_steps=total_steps,finished_monotonic_ns=time.monotonic_ns(),
                    termination=termination,scope='physical owner will execute no more mj_step; sealing records only'))
            trace.close()
        if closure_checks is not None:
            status=graph.status()
            write_new(directory/'closure_measurement.json',closure_checks.result(status.get('closure_endpoint'),termination))
        finger_tracking_ref=None
        if finger_tracking is not None:
            report=finger_tracking.report(physical_steps=total_steps,
                world_checked_steps=closure_checks.samples,world_closing_steps=closure_checks.closing_samples)
            report.update(run_id=args.run_id,cycle=cycle,termination=termination,
                source=reference(Path(__file__).with_name('closure_finger_tracking.py')),
                configuration=reference(directory/'configuration_criteria.json'))
            finger_tracking_ref=write_new(directory/'closure_finger_tracking.json',report)
        # If throttling skipped the last actual step, publish that measured
        # terminal state once. Never advance sequence without physical progress.
        if total_steps>last['real_mj_step_calls'] and np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all():
            try:
                terminal=telemetry(capture(sequence+1,cycle,graph.phase() if graph else component.phase if component else 'gravity_hold','live_mj_step',total_steps))
                sequence+=1;last=terminal
            except Exception as exc:
                round_event('terminal_capture_failed',error=str(exc))
        final_arm_speed=(max(abs(v) for v in last_measurement['joint_qvel'][:6]) if last_measurement else None)
        limits=config['engineering_stability_criteria']
        stability_qualified=bool(args.qualify_stability and termination=='completed'
            and simulated+1e-9>=limits['minimum_simulated_sec'] and final_arm_speed<=limits['final_arm_speed_rad_s']
            and support_samples==len(costs) and len(costs)>0
            and (finger_tracking is None or finger_tracking.strict_passed))
        result=dict(schema=1,run_id=args.run_id,cycle=cycle,termination=termination,error=error,
            trajectory_component=component.evaluate(last_measurement,termination,simulated) if component else None,
            measured_arm_travel_rad=(arm_max-arm_min).tolist(),
            stability_qualified=stability_qualified,model_profile=args.profile,
            closure_finger_tracking=finger_tracking_ref,
            started_utc_ns=first_stamp,ended_utc_ns=time.time_ns(),model=reference(c['scene']/'model.xml'),
            configuration=reference(directory/'configuration_criteria.json'),seed=config['seed'],
            metrics=metrics(costs,simulated,controller,observation,serialization,publication,waiting),
            production_graph_sec=graph_ns/1e9,
            idle_planning_wait_sec=idle_wait_ns/1e9,idle_planning_wait_calls=idle_wait_calls,
            original_task_result=graph.start_response if graph else None,
            numeric_and_limits_completed=termination=='completed',success=None,success_evaluation='not_evaluated',
            grasp_status='BLOCKED',contact_grasp_success=None,lift_success=None,full_autonomous_grasp=False,
            grasp_blockers=BLOCKERS,observed=dict(last=last_measurement,min_target_height_m=minimum_height,max_target_height_m=maximum_height,
                max_absolute_joint_target_error=max_error,supported_samples=support_samples),
            stability_measurements=dict(max_arm_speed_rad_s=max_arm_speed,max_arm_error_rad=max_arm_error,
                max_finger_error_m=max_finger_error,max_mimic_residual_m=max_mimic_residual,final_arm_speed_rad_s=final_arm_speed),
            raw_trajectory=reference(directory/'trajectory.jsonl'),qpos_written_after_reset=False,hardware_connected=False)
        write_new(directory/'results.json',result)
        (directory/'analysis_summary.md').write_text('A 真实物理基线：'+termination+'。抓取/闭合/抬升 BLOCKED；success=null。\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        round_event('round_finished',termination=termination,steps=len(costs));event_log.close();rounds.append(result)
        last=dict(last,mode='between_live_cycles' if termination=='completed' and cycle+1<args.rounds else 'finished_mj_step',
                  phase='between_rounds' if termination=='completed' and cycle+1<args.rounds else 'finished',termination=termination)
        last['telemetry']['task']=completed_stage_status(last['telemetry']['task'],result['trajectory_component'],termination)
        atomic_json(output/'latest.json',last)
        print(json.dumps(dict(cycle=cycle,termination=termination,metrics=result['metrics'])),flush=True)
        if termination!='completed':break
    last=dict(last,mode='finished_mj_step',phase='finished')
    last['telemetry']['task']['stopped']=True
    atomic_json(output/'latest.json',last)
    result=dict(schema=1,run_id=args.run_id,rounds=rounds,planned_rounds=args.rounds,total_physical_steps=total_steps,
        physics_wall_sec=time.monotonic()-start,publication_barrier_wait_sec=barrier_wait,
        completed_without_numeric_or_limit_failure=bool(rounds) and all(r['termination']=='completed' for r in rounds),
        stability_qualified=bool(rounds) and all(r['stability_qualified'] for r in rounds),
        trajectory_component_passed=(bool(rounds) and all(r['trajectory_component']['passed'] for r in rounds)) if component else None,
        success=None,grasp_status='BLOCKED',full_autonomous_grasp=False,hardware_connected=False)
    if args.main_motion_speed_component:
        try:
            component.close()
            atexit.unregister(component.close)
        except BaseException as exc:
            result.setdefault('finalization_failures',[]).append(dict(stage='main_motion_speed_component.close',
                phase='pre_close',type=type(exc).__name__,message=str(exc)))
    exit_code=seal_worker_result(result,output,camera,graph,export_sensor_packet=args.export_sensor_packet)
    event('physics_finished',total_physical_steps=total_steps);all_events.close()
    return exit_code


if __name__=='__main__':raise SystemExit(main())
