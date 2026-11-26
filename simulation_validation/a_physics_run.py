"""Default read-only plan; one bounded isolated A experiment and collection."""
import argparse
import fcntl
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from .evidence import reference, write_new
from .isolation import _storage, WORKSPACE
from .publication import publish, atomic_replace_json, confined
from .a_model_semantics import PROFILES
from .source_motion_budget import validate_run_budget, sensor_capture_hz
from .finalization_watchdog import closing_reserve


def supervise_finalization(output, run_id, last_real_steps, now_ns, *,
                          process_rgbd, physical_deadline, deadline,
                          closing_reserve_sec, stalled=False, watchdog=None, progress_timeout_sec=5., live_observation_clock=False):
    """Keep physical and post-step budgets separate under one total bound.

    A process sensor's real owner marker starts a single, immutable sealing
    observation. Only that stage may use the closing reserve. The ordinary
    nonprocess five-second progress and ten-second completion policy is kept.
    """
    if now_ns/1e9 >= deadline:
        raise TimeoutError('overall_wall_budget')
    marker = Path(output)/'stepping_finished.json'
    if process_rgbd and (watchdog is not None or marker.exists()):
        from .sensor_finalization import observe
        observed=observe(output, run_id, last_real_steps, None if live_observation_clock else now_ns, watchdog)
        if live_observation_clock and time.monotonic_ns()/1e9 >= deadline:
            raise TimeoutError('overall_wall_budget')
        return observed
    if now_ns/1e9 >= physical_deadline:
        raise TimeoutError('overall_wall_budget')
    if stalled:
        if marker.exists():
            from .finalization_watchdog import validate_completion
            validate_completion(json.loads(marker.read_bytes()), run_id, last_real_steps,
                                now_ns, closing_reserve_sec)
        else:
            raise TimeoutError('physical_progress_watchdog_5s' if progress_timeout_sec==5. else
                'physical_progress_watchdog_%gs'%progress_timeout_sec)
    return watchdog


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('plan','run'),default='plan',nargs='?')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-manifest',type=Path,required=True)
    parser.add_argument('--static-scene',type=Path,required=True)
    parser.add_argument('--static-zip',type=Path,required=True)
    parser.add_argument('--publication-root',type=Path,required=True)
    parser.add_argument('--publication-pointer',type=Path,required=True)
    parser.add_argument('--rounds',type=int,choices=range(1,11),default=1)
    parser.add_argument('--round-sim-sec',type=float,default=4.)
    parser.add_argument('--max-wall-sec',type=float,default=120.)
    parser.add_argument('--idle-planning-delay-ms',type=float,default=0.,
        help='explicit 0/20ms CPU-yield contrast before task motion; no physics or gate changes')
    parser.add_argument('--pixel-dedup-compute',action='store_true',
        help='explicit lossless integer-pixel sort in isolated observation search')
    parser.add_argument('--observation-search-process',action='store_true',
        help='explicit original-search worker sharing the original total deadline')
    parser.add_argument('--parallel-observation-directions',action='store_true',
        help='explicit independent-phase six-direction scheduling within the original shared deadline')
    parser.add_argument('--mimic-solver-contrast',action='store_true',
        help='explicit approved A equality reference 20ms to 4ms comparison; other physics unchanged')
    parser.add_argument('--graph-thread-switch-ms',type=float,choices=(0,.1,1),default=0,
        help='explicit graph-interpreter-only fixed 0.1/1ms scheduling contrast; original deadlines unchanged')
    parser.add_argument('--graph-direct-pipe',action='store_true',
        help='explicit synchronous anonymous-pipe contrast; every command commit acknowledged before physics')
    parser.add_argument('--graph-ipc-wall-budget-sec',type=float,choices=(3.,30.),default=3.,
        help='explicit qualified physical-time direct-IPC host resource budget; source deadlines unchanged')
    parser.add_argument('--actuation-response-candidate',action='store_true',
        help='explicit isolated candidate for re-probing already confirmed actuation')
    parser.add_argument('--reference-write-barrier-candidate',action='store_true',
        help='explicit isolated candidate suppressing optional SDK writes at a paired transaction gate')
    parser.add_argument('--arm-write-barrier-candidate',action='store_true',
        help='qualified isolated candidate serializing SDK writes across the original ARM transaction')
    parser.add_argument('--closure-endpoint-handshake-candidate',action='store_true',help='explicit bounded original terminal-state source-step drain; no task success change')
    parser.add_argument('--completion-source-poll-candidate',action='store_true',
        help='qualified isolated completion polling follows actual source-clock window; finite real watchdog retained')
    parser.add_argument('--quiesce-idle-drain-candidate',action='store_true',
        help='qualified isolated wait for original terminal idle SDK readiness')
    parser.add_argument('--prepare-delivery-candidate',action='store_true',
        help='qualified isolated delivery handoff before the original first driver PREPARE')
    parser.add_argument('--contact-linear-tolerance-candidate',action='store_true')
    parser.add_argument('--post-commit-stationary-candidate',action='store_true',
        help='qualified isolated wait for original post-COMMIT stationary evidence')
    parser.add_argument('--contact-geometry-baseline-candidate',action='store_true',
        help='explicit isolated candidate selecting the geometric baseline in its declared reference domain')
    parser.add_argument('--graph-source-speed-profiles',action='store_true',
        help='bind original active-planner speed proofs to exact isolated action bytes')
    parser.add_argument('--graph-connection-delivery',action='store_true',
        help='explicit independent original ROS connection callback scheduling; original bytes and checks retained')
    parser.add_argument('--exact-prefix-derivative-proof',action='store_true',
        help='explicit independent closure-phase exact derivative enclosure; original prefix gates unchanged')
    parser.add_argument('--time-scale',type=float,default=1.,
        help='wall pacing only for one frozen trajectory component; physics dt is unchanged')
    parser.add_argument('--cpus',default='4,6')
    parser.add_argument('--baseline-result',type=Path)
    parser.add_argument('--profile',choices=PROFILES,default='original')
    parser.add_argument('--opening-m',type=float)
    parser.add_argument('--qualify-stability',action='store_true')
    parser.add_argument('--telemetry-rgbd',action='store_true')
    parser.add_argument('--render-session',type=Path,help='explicit Windows GPU RGB-D data activation')
    parser.add_argument('--pipelined-rgbd',action='store_true',
        help='one immutable actual-state RGB-D exposure in flight; source deadlines unchanged')
    parser.add_argument('--process-rgbd',action='store_true',
        help='existing sensor checks and recording in an isolated private-state process')
    parser.add_argument('--task-clock',choices=('wall','physics'),default='wall',
        help='explicit independent physical-chain time domain; host watchdogs stay real')
    parser.add_argument('--private-memory-policy',choices=('default','no_thp'),default='default',
        help='explicit isolated process-page comparison; no host policy change')
    parser.add_argument('--record-sensor-stream',action='store_true',
        help='record actual sensor-only frames for later offline perception; no live task authority')
    parser.add_argument('--sensor-fault',type=Path,
        help='explicit uncalibrated depth-stress config; original and derived streams retained')
    parser.add_argument('--diagnostic-rgbd-hz',type=float,
        help='Ubuntu diagnostic images only; forbidden when an algorithm consumes RGB-D')
    parser.add_argument('--nominal-camera-registration',type=Path)
    parser.add_argument('--measured-camera-configuration',type=Path)
    parser.add_argument('--native-moveit-build',type=Path)
    parser.add_argument('--orientation-policy',choices=('original','contact_first'),default='original')
    parser.add_argument('--initial-scene',type=Path)
    parser.add_argument('--world-object',type=Path,
        help='private <=40mm opaque box world; geometry/density derivation never sent to the algorithm')
    parser.add_argument('--initial-checkpoint',type=Path,
        help='initialize from completed real physics; no task history or plan authority restored')
    parser.add_argument('--production-graph-config',type=Path,
        help='isolated original-node sensor integration; execution requires an explicit adapter')
    parser.add_argument('--gpu-inference-channel',type=Path,
        help='explicit data-only spool to separately qualified WSL CUDA worker; no network in task process')
    parser.add_argument('--virtual-execution',action='store_true',
        help='enable the isolated, measured-feedback actuator adapter; original gates remain mandatory')
    parser.add_argument('--message-latency-ms',type=float,default=0.,
        help='explicit simulated queued publication latency; source timestamps and safety gates unchanged')
    parser.add_argument('--initial-target-policy',choices=('original','unique_interior'),default='original',
        help='explicit simulation-only initial intent policy; original tracking and motion gates remain unchanged')
    parser.add_argument('--candidate-height-policy',choices=('original','palm_clearance'),default='original',
        help='isolated measured-geometry proposal; all original gates remain mandatory')
    parser.add_argument('--rgb-search-policy',choices=('original','same_frame_measured_prism'),default='original',
        help='isolated current-measurement crop after an original RGB boundary rejection only')
    parser.add_argument('--twin-scene-manifest',type=Path)
    parser.add_argument('--twin-qualification',type=Path)
    parser.add_argument('--closure-phase-qualification',type=Path)
    parser.add_argument('--closure-phase-study',action='store_true',
        help='explicit independent simulation phase through loaded closure, without lift or hardware claims')
    parser.add_argument('--closure-finger-tracking-policy',
        choices=('strict','dynamic_closure_measurement_v1'),default='strict',
        help='explicit no-lift closure error measurement; static 1mm qualification remains strict')
    parser.add_argument('--closure-sensor-stress',action='store_true',
        help='explicit depth-only derived-input contrast; requires frozen --sensor-fault and both recordings')
    parser.add_argument('--initial-contact-variant',action='store_true',
        help='bounded isolated lateral placement proposal; original production default remains unchanged')
    parser.add_argument('--prediction-budget-stop',action='store_true',
        help='stop the unchecked candidate tail after the unchanged shared prediction budget')
    parser.add_argument('--contact-validation-order',choices=('original','terminal_first'),default='original')
    parser.add_argument('--feedback-model',choices=('continuous','sdk_encoder'),default='continuous',
        help='explicit virtual joint observation model; raw physics is always retained')
    parser.add_argument('--trajectory-component',type=Path)
    parser.add_argument('--motion-stage',type=Path)
    parser.add_argument('--observation-sensor-continuity',action='store_true',
        help='one recorded movement with original-rate continuous perception and deferred planning; no task actuation')
    parser.add_argument('--complete-task-study',action='store_true',
        help='one isolated full task with a finite outer lifetime; all original internal deadlines remain unchanged')
    parser.add_argument('--observation-task-study',action='store_true',
        help='one bounded original observation search/motion; contact twin remains unavailable; no lift')
    parser.add_argument('--observation-sensor-stress',action='store_true',
        help='explicit derived sensor contrast within observation task study; requires --sensor-fault')
    args=parser.parse_args()
    from .closure_finger_tracking import validate_scope as validate_closure_finger_tracking
    finger_tracking_policy=validate_closure_finger_tracking(args)
    from .closure_endpoint_handoff import validate_scope as validate_closure_endpoint_handoff
    validate_closure_endpoint_handoff(args)
    from .completion_source_poll import validate_scope as validate_completion_source_poll
    validate_completion_source_poll(args.completion_source_poll_candidate,
        qualified_phase=bool(args.closure_phase_qualification),
        virtual_execution=args.virtual_execution,task_clock=args.task_clock)
    from .graph_process import validate_graph_ipc_wall_budget, graph_progress_watchdog_sec
    validate_graph_ipc_wall_budget(args.graph_ipc_wall_budget_sec,
        graph_direct_pipe=args.graph_direct_pipe,
        qualified_phase=bool(args.closure_phase_qualification), task_clock_mode=args.task_clock)
    progress_watchdog_sec=graph_progress_watchdog_sec(args.graph_ipc_wall_budget_sec,
        graph_direct_pipe=args.graph_direct_pipe,
        qualified_phase=bool(args.closure_phase_qualification), task_clock_mode=args.task_clock)
    if args.private_memory_policy!='default' and not (
            args.render_session and args.closure_phase_study and args.rounds==1):
        raise ValueError('private memory comparison requires one isolated GPU closure study')
    if args.render_session:
        from .render_channel import load_session
        render=load_session(args.render_session)
        if 'transport_policy' in render and not (args.task_clock=='physics'
                and args.virtual_execution and args.closure_phase_qualification):
            raise ValueError('functional render policy requires qualified virtual physical-time task')
        if not (render['purpose']=='complete_closure_task'
                and args.telemetry_rgbd and args.closure_phase_study and args.rounds==1
                and Path(render['physics_output'])==args.output.resolve()/'physics'):
            raise ValueError('Windows render session must bind this single isolated closure study')
    if args.pipelined_rgbd and not (args.render_session and args.closure_phase_study
                                  and args.production_graph_config and args.record_sensor_stream):
        raise ValueError('RGB-D pipeline requires recorded isolated GPU closure task')
    if args.process_rgbd and not args.pipelined_rgbd:
        raise ValueError('process RGB-D requires the recorded exposure pipeline')
    closing_reserve_sec=closing_reserve(args.process_rgbd,args.max_wall_sec)
    if args.task_clock!='wall' and not (args.closure_phase_study and args.production_graph_config
                                       and args.virtual_execution and args.rounds==1):
        raise ValueError('physical task clock requires one explicit independent closure task')
    if not 0.<=args.message_latency_ms<=1000.:parser.error('message latency must be finite and within 0..1000 ms')
    validate_run_budget(args)
    if args.pixel_dedup_compute and not args.production_graph_config:
        raise ValueError('pixel computation contrast requires the isolated task graph')
    if args.observation_search_process and not args.production_graph_config:
        raise ValueError('observation computation process requires isolated task graph')
    if args.parallel_observation_directions and not (args.observation_search_process and args.closure_phase_study):
        raise ValueError('parallel observation directions require explicit isolated closure phase and search process')
    if args.mimic_solver_contrast and not (args.closure_phase_study and args.profile=='mimic_adjacent_implicit'):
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
    from .prepare_delivery_candidate import validate_scope as validate_prepare_delivery
    validate_prepare_delivery(getattr(args,'prepare_delivery_candidate',False),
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
    if args.world_object:
        from .world_object import validate
        validate(json.loads(args.world_object.read_bytes()))
        if (not args.initial_scene or args.rounds!=1
                or args.initial_checkpoint or args.trajectory_component or args.motion_stage):
            raise ValueError('private object world requires one matching new scene; no historical checkpoint or trajectory owner')
    if args.sensor_fault:
        if not (args.production_graph_config and args.record_sensor_stream):
            raise ValueError('sensor stress requires the original graph and both sensor recordings')
        from .sensor_fault import validate
        validate(json.loads(args.sensor_fault.read_bytes()))
    if args.initial_checkpoint and (args.initial_scene or args.trajectory_component or args.motion_stage or args.rounds!=1):
        raise ValueError('physical checkpoint requires one session and sole initial-state ownership')
    if args.record_sensor_stream and (not args.telemetry_rgbd or not args.nominal_camera_registration or args.rounds!=1):
        raise ValueError('sensor stream requires one round with qualified virtual optics')
    if args.diagnostic_rgbd_hz is not None:
        if args.production_graph_config or not args.telemetry_rgbd:
            raise ValueError('diagnostic RGB-D cadence requires display-only telemetry')
        sensor_capture_hz(diagnostic_hz=args.diagnostic_rgbd_hz)
    if args.gpu_inference_channel:
        from .gpu_channel import load_session
        session=load_session(args.gpu_inference_channel)
        if not args.production_graph_config or args.output.parent.resolve()!=Path(session['experiment_root']):
            raise ValueError('CUDA channel requires the original graph in its bound experiment directory')
        if args.rounds!=1:raise ValueError('live CUDA validation is a single bounded experiment')
    if args.virtual_execution and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('virtual execution requires the original graph and native planner')
    if args.prediction_budget_stop and not (args.virtual_execution and (args.twin_qualification or args.closure_phase_qualification)):
        raise ValueError('prediction budget stop requires the qualified isolated task path')
    if args.initial_target_policy!='original' and not args.production_graph_config:
        raise ValueError('initial target policy requires the explicit production graph experiment')
    if args.candidate_height_policy!='original' and not args.production_graph_config:
        raise ValueError('candidate height policy requires the explicit production graph experiment')
    if args.rgb_search_policy!='original' and not args.production_graph_config:
        raise ValueError('RGB search policy requires the explicit production graph experiment')
    if args.twin_qualification and args.closure_phase_qualification:
        raise ValueError('one prediction acceptance scope required')
    if bool(args.twin_scene_manifest)!=bool(args.twin_qualification or args.closure_phase_qualification):
        raise ValueError('a qualified twin requires both immutable scene and acceptance proof')
    if (args.twin_qualification or args.closure_phase_qualification) and not args.virtual_execution:
        raise ValueError('qualified twin integration requires the explicit virtual execution experiment')
    if args.initial_contact_variant and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('initial contact variant requires the original graph and native planner')
    if args.contact_validation_order!='original' and not (args.production_graph_config and args.native_moveit_build):
        raise ValueError('validation ordering experiment requires original graph and native planner')
    if args.feedback_model!='continuous' and not args.virtual_execution:
        raise ValueError('encoder observation experiment requires the explicit virtual execution adapter')
    storage,binding=_storage(args.output,'ssd')
    pubroot=args.publication_root.resolve(strict=True)
    confined(args.output,pubroot);confined(args.publication_pointer,pubroot)
    if args.rounds>1:
        if args.baseline_result is None:raise ValueError('read and supply a completed baseline before display batch')
        baseline=json.loads(args.baseline_result.read_bytes())
        if not baseline.get('completed_without_numeric_or_limit_failure'):
            raise ValueError('baseline did not complete without numeric/limit failure')
        if len(baseline.get('rounds',[]))!=1:raise ValueError('one-round baseline required')
        prior=json.loads(Path(baseline['rounds'][0]['configuration']['path']).read_text())
        if prior['round_sim_sec']!=args.round_sim_sec:raise ValueError('batch must use same baseline configuration')
        if prior.get('time_scale',1.)!=args.time_scale:raise ValueError('batch must retain baseline pacing')
        if prior.get('profile','original')!=args.profile or prior.get('opening_request_m')!=args.opening_m:
            raise ValueError('batch must use the same model profile and opening as baseline')
        if prior.get('qualification_enabled',False)!=args.qualify_stability:
            raise ValueError('batch must retain baseline qualification criteria')
        if prior.get('telemetry_rgbd',False)!=args.telemetry_rgbd:
            raise ValueError('batch must retain baseline camera mode')
        if prior.get('diagnostic_rgbd_hz')!=args.diagnostic_rgbd_hz:
            raise ValueError('batch must retain baseline diagnostic camera rate')
        if prior.get('nominal_camera_registration')!=(reference(args.nominal_camera_registration) if args.nominal_camera_registration else None):
            raise ValueError('batch must retain baseline optical model')
        if prior.get('measured_camera_configuration')!=(reference(args.measured_camera_configuration) if args.measured_camera_configuration else None):
            raise ValueError('batch must retain measured camera source')
        if prior.get('private_initial_scene')!=(reference(args.initial_scene) if args.initial_scene else None):
            raise ValueError('batch must retain the baseline initial scene')
        if prior.get('production_graph_config')!=(reference(args.production_graph_config) if args.production_graph_config else None):
            raise ValueError('batch must retain the production graph configuration')
        if prior.get('sensor_fault')!=(reference(args.sensor_fault) if args.sensor_fault else None):
            raise ValueError('batch must retain the explicit sensor stress configuration')
        if prior.get('native_moveit_build')!=(reference(args.native_moveit_build) if args.native_moveit_build else None):
            raise ValueError('batch must retain native planner build')
        if prior.get('orientation_policy','original')!=args.orientation_policy:
            raise ValueError('batch must retain orientation policy')
        if prior.get('contact_validation_order','original')!=args.contact_validation_order:
            raise ValueError('batch must retain contact validation order')
        if prior.get('feedback_model','continuous')!=args.feedback_model:
            raise ValueError('batch must retain virtual feedback observation model')
        if prior.get('initial_target_policy','original')!=args.initial_target_policy:
            raise ValueError('batch must retain initial target selection policy')
        if prior.get('candidate_height_policy','original')!=args.candidate_height_policy:
            raise ValueError('batch must retain candidate height policy')
        if prior.get('rgb_search_policy','original')!=args.rgb_search_policy:
            raise ValueError('batch must retain RGB search policy')
        if prior.get('graph_thread_switch_ms',0)!=args.graph_thread_switch_ms:
            raise ValueError('batch must retain graph thread scheduling')
        for key in ('virtual_execution','initial_contact_variant','prediction_budget_stop','mimic_solver_contrast','graph_direct_pipe','graph_connection_delivery','graph_source_speed_profiles','closure_sensor_stress','actuation_response_candidate','reference_write_barrier_candidate','contact_geometry_baseline_candidate','post_commit_stationary_candidate','contact_linear_tolerance_candidate','completion_source_poll_candidate'):
            if prior.get(key,False)!=getattr(args,key):
                raise ValueError('batch must retain '+key)
        if prior.get('arm_write_barrier_candidate',False)!=getattr(args,'arm_write_barrier_candidate',False):
            raise ValueError('batch must retain arm_write_barrier_candidate')
        if prior.get('quiesce_idle_drain_candidate',False)!=getattr(args,'quiesce_idle_drain_candidate',False):
            raise ValueError('batch must retain quiesce_idle_drain_candidate')
        if prior.get('prepare_delivery_candidate',False)!=getattr(args,'prepare_delivery_candidate',False):
            raise ValueError('batch must retain prepare_delivery_candidate')
        for key in ('twin_scene_manifest','twin_qualification','closure_phase_qualification'):
            value=getattr(args,key)
            if prior.get(key)!=(reference(value) if value else None):
                raise ValueError('batch must retain '+key)
        if prior.get('trajectory_component')!=(reference(args.trajectory_component) if args.trajectory_component else None):
            raise ValueError('batch must retain trajectory component input')
        if args.trajectory_component and not baseline.get('trajectory_component_passed'):
            raise ValueError('baseline did not qualify trajectory component')
        if prior.get('motion_stage')!=(reference(args.motion_stage) if args.motion_stage else None):
            raise ValueError('batch must retain measured stage checkpoint')
        if args.motion_stage and not baseline.get('trajectory_component_passed'):
            raise ValueError('baseline did not qualify motion stage')
        if args.qualify_stability and not baseline.get('stability_qualified'):
            raise ValueError('baseline did not qualify holding stability')
        if prior['frozen_source_manifest']['sha256']!=reference(args.source_manifest)['sha256']:
            raise ValueError('batch must use the same frozen code as baseline')
    plan=dict(schema=1,kind='bounded_A_dynamic_component',operation=args.operation,rounds=args.rounds,
        round_sim_sec=args.round_sim_sec,max_wall_sec=args.max_wall_sec,time_scale=args.time_scale,source_manifest=reference(args.source_manifest),
        wall_budget=dict(total_sec=args.max_wall_sec,closing_reserve_sec=closing_reserve_sec,
                         physical_window_sec=args.max_wall_sec-closing_reserve_sec),
        idle_planning_delay_ms=args.idle_planning_delay_ms,pixel_dedup_compute=args.pixel_dedup_compute,
        observation_search_process=args.observation_search_process,
        parallel_observation_directions=args.parallel_observation_directions,
        mimic_solver_contrast=args.mimic_solver_contrast,
        exact_prefix_derivative_proof=args.exact_prefix_derivative_proof,
        profile=args.profile,opening_m=args.opening_m,qualification_enabled=args.qualify_stability,
        closure_finger_tracking_policy=finger_tracking_policy,
        telemetry_rgbd=args.telemetry_rgbd,diagnostic_rgbd_hz=args.diagnostic_rgbd_hz,
        record_sensor_stream=args.record_sensor_stream,
        sensor_fault=reference(args.sensor_fault) if args.sensor_fault else None,
        observation_sensor_continuity=args.observation_sensor_continuity,
        complete_task_study=args.complete_task_study,
        observation_task_study=args.observation_task_study,
        observation_sensor_stress=args.observation_sensor_stress,
        world_object=reference(args.world_object) if args.world_object else None,
        nominal_camera_registration=reference(args.nominal_camera_registration) if args.nominal_camera_registration else None,
        measured_camera_configuration=reference(args.measured_camera_configuration) if args.measured_camera_configuration else None,
        private_initial_scene=reference(args.initial_scene) if args.initial_scene else None,
        initial_checkpoint=reference(args.initial_checkpoint) if args.initial_checkpoint else None,
        production_graph_config=reference(args.production_graph_config) if args.production_graph_config else None,
        gpu_inference_channel=reference(args.gpu_inference_channel) if args.gpu_inference_channel else None,
        render_session=reference(args.render_session) if args.render_session else None,
        private_memory_policy=args.private_memory_policy,
        message_latency_ms=args.message_latency_ms,
        native_moveit_build=reference(args.native_moveit_build) if args.native_moveit_build else None,
        orientation_policy=args.orientation_policy,
        virtual_execution=args.virtual_execution,initial_contact_variant=args.initial_contact_variant,
        contact_validation_order=args.contact_validation_order,
        feedback_model=args.feedback_model,
        initial_target_policy=args.initial_target_policy,
        candidate_height_policy=args.candidate_height_policy,
        rgb_search_policy=args.rgb_search_policy,
        graph_thread_switch_ms=args.graph_thread_switch_ms,
        graph_direct_pipe=args.graph_direct_pipe,
        graph_ipc_wall_budget_sec=args.graph_ipc_wall_budget_sec,
        physical_progress_watchdog_sec=progress_watchdog_sec,
        actuation_response_candidate=args.actuation_response_candidate,
        reference_write_barrier_candidate=args.reference_write_barrier_candidate,
        arm_write_barrier_candidate=getattr(args,'arm_write_barrier_candidate',False),
        quiesce_idle_drain_candidate=getattr(args,'quiesce_idle_drain_candidate',False),
        prepare_delivery_candidate=getattr(args,'prepare_delivery_candidate',False),
        closure_endpoint_handshake_candidate=getattr(args,'closure_endpoint_handshake_candidate',False),
        completion_source_poll_candidate=args.completion_source_poll_candidate,
        contact_geometry_baseline_candidate=args.contact_geometry_baseline_candidate,
        post_commit_stationary_candidate=args.post_commit_stationary_candidate,
        contact_linear_tolerance_candidate=args.contact_linear_tolerance_candidate,
        graph_connection_delivery=args.graph_connection_delivery,
        graph_source_speed_profiles=args.graph_source_speed_profiles,
        pipelined_rgbd=args.pipelined_rgbd,
        process_rgbd=args.process_rgbd,
        task_clock=args.task_clock,
        prediction_budget_stop=args.prediction_budget_stop,
        twin_scene_manifest=reference(args.twin_scene_manifest) if args.twin_scene_manifest else None,
        twin_qualification=reference(args.twin_qualification) if args.twin_qualification else None,
        closure_phase_qualification=reference(args.closure_phase_qualification) if args.closure_phase_qualification else None,
        closure_phase_study=args.closure_phase_study,
        closure_sensor_stress=args.closure_sensor_stress,
        trajectory_component=reference(args.trajectory_component) if args.trajectory_component else None,
        motion_stage=reference(args.motion_stage) if args.motion_stage else None,
        static_manifest=reference(args.static_scene/'manifest.json'),static_zip=reference(args.static_zip),
        baseline_result=reference(args.baseline_result) if args.baseline_result else None,
        publication_root=str(pubroot),publication_pointer=str(args.publication_pointer),storage_binding=binding,
        hardware_connected=False,auto_retry=False,grasp_status='BLOCKED',success=None)
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    lock=(args.publication_pointer.parent/'experiment_writer.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    args.output.mkdir();write_new(args.output/'plan.json',plan)
    run_id='mujoco-'+uuid.uuid4().hex;physics=args.output/'physics'
    command=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(physics),
        '--source-manifest',str(args.source_manifest),'--cpus',args.cpus,'--timeout-sec',str(args.max_wall_sec+40.),'--',
        '-m','simulation_validation.a_physics_worker','--static-scene',str(args.static_scene),
        '--static-zip',str(args.static_zip),'--run-id',run_id,'--rounds',str(args.rounds),
        '--round-sim-sec',str(args.round_sim_sec),'--max-wall-sec',str(args.max_wall_sec),
        '--time-scale',str(args.time_scale),'--idle-planning-delay-ms',str(args.idle_planning_delay_ms),'--pace']
    command+=['--profile',args.profile]
    if args.pixel_dedup_compute:command+=['--pixel-dedup-compute']
    if args.observation_search_process:command+=['--observation-search-process']
    if args.parallel_observation_directions:command+=['--parallel-observation-directions']
    if args.mimic_solver_contrast:command+=['--mimic-solver-contrast']
    if args.exact_prefix_derivative_proof:command+=['--exact-prefix-derivative-proof']
    if args.graph_thread_switch_ms:command+=['--graph-thread-switch-ms',str(args.graph_thread_switch_ms)]
    if args.graph_direct_pipe:command+=['--graph-direct-pipe']
    if args.graph_ipc_wall_budget_sec!=3.:command+=['--graph-ipc-wall-budget-sec',str(args.graph_ipc_wall_budget_sec)]
    if args.actuation_response_candidate:command+=['--actuation-response-candidate']
    if args.reference_write_barrier_candidate:command+=['--reference-write-barrier-candidate']
    if getattr(args,'arm_write_barrier_candidate',False):command+=['--arm-write-barrier-candidate']
    if getattr(args,'quiesce_idle_drain_candidate',False):command+=['--quiesce-idle-drain-candidate']
    if getattr(args,'prepare_delivery_candidate',False):command+=['--prepare-delivery-candidate']
    if getattr(args,'closure_endpoint_handshake_candidate',False):command+=['--closure-endpoint-handshake-candidate']
    if args.completion_source_poll_candidate:command+=['--completion-source-poll-candidate']
    if args.contact_geometry_baseline_candidate:command+=['--contact-geometry-baseline-candidate']
    if args.post_commit_stationary_candidate:command+=['--post-commit-stationary-candidate']
    if args.contact_linear_tolerance_candidate:command+=['--contact-linear-tolerance-candidate']
    if args.graph_connection_delivery:command+=['--graph-connection-delivery']
    if args.graph_source_speed_profiles:command+=['--graph-source-speed-profiles']
    if args.opening_m is not None:command+=['--opening-m',str(args.opening_m)]
    if args.qualify_stability:command+=['--qualify-stability']
    if finger_tracking_policy!='strict':
        command+=['--closure-finger-tracking-policy',finger_tracking_policy]
    if args.telemetry_rgbd:command+=['--telemetry-rgbd']
    if args.render_session:command+=['--render-session',str(args.render_session)]
    if args.pipelined_rgbd:command+=['--pipelined-rgbd']
    if args.process_rgbd:command+=['--process-rgbd']
    if args.closure_sensor_stress:command+=['--closure-sensor-stress']
    command+=['--task-clock',args.task_clock]
    if args.private_memory_policy!='default':command+=['--private-memory-policy',args.private_memory_policy]
    if args.record_sensor_stream:command+=['--record-sensor-stream']
    if args.sensor_fault:command+=['--sensor-fault',str(args.sensor_fault)]
    if args.diagnostic_rgbd_hz is not None:command+=['--diagnostic-rgbd-hz',str(args.diagnostic_rgbd_hz)]
    if args.nominal_camera_registration:command+=['--nominal-camera-registration',str(args.nominal_camera_registration)]
    if args.measured_camera_configuration:command+=['--measured-camera-configuration',str(args.measured_camera_configuration)]
    if args.initial_scene:command+=['--initial-scene',str(args.initial_scene)]
    if args.world_object:command+=['--world-object',str(args.world_object)]
    if args.initial_checkpoint:command+=['--initial-checkpoint',str(args.initial_checkpoint)]
    if args.production_graph_config:command+=['--production-graph-config',str(args.production_graph_config)]
    if args.gpu_inference_channel:command+=['--gpu-inference-channel',str(args.gpu_inference_channel)]
    if args.native_moveit_build:command+=['--native-moveit-build',str(args.native_moveit_build)]
    if args.virtual_execution:command+=['--virtual-execution']
    if args.initial_contact_variant:command+=['--initial-contact-variant']
    if args.prediction_budget_stop:command+=['--prediction-budget-stop']
    command+=['--contact-validation-order',args.contact_validation_order]
    command+=['--feedback-model',args.feedback_model]
    command+=['--initial-target-policy',args.initial_target_policy,
              '--candidate-height-policy',args.candidate_height_policy,
              '--rgb-search-policy',args.rgb_search_policy,
              '--message-latency-ms',str(args.message_latency_ms)]
    if args.twin_scene_manifest:command+=['--twin-scene-manifest',str(args.twin_scene_manifest)]
    if args.twin_qualification:command+=['--twin-qualification',str(args.twin_qualification)]
    if args.closure_phase_qualification:command+=['--closure-phase-qualification',str(args.closure_phase_qualification)]
    if args.closure_phase_study:command+=['--closure-phase-study']
    if args.trajectory_component:command+=['--trajectory-component',str(args.trajectory_component)]
    if args.motion_stage:command+=['--motion-stage',str(args.motion_stage)]
    if args.observation_sensor_continuity:command+=['--observation-sensor-continuity']
    if args.complete_task_study:command+=['--complete-task-study']
    if args.observation_task_study:command+=['--observation-task-study']
    if args.observation_sensor_stress:command+=['--observation-sensor-stress']
    command+=['--orientation-policy',args.orientation_policy]
    write_new(args.output/'command.json',dict(argv=command,run_id=run_id))
    stopping=False
    def stop(signum,frame):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    events=(args.output/'events.jsonl').open('x',buffering=1)
    def event(name,**fields):events.write(json.dumps(dict(event=name,utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**fields))+'\n')
    event('orchestrator_started',run_id=run_id)
    began=time.monotonic();published=False;released=False;error=None;last_progress=None;last_progress_at=None
    # The bound includes serialization, trajectory hashing and the isolation
    # audit. Killing the supervisor immediately also kills its bwrap child.
    # Reserve a bounded closing interval so the actual worker can save results.
    deadline=began+args.max_wall_sec
    physical_deadline=deadline-closing_reserve_sec
    timings={};stop_requested_at=None;interrupt_at=None;sealing_watchdog=None
    with (args.output/'isolation_supervisor.log').open('x') as log:
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,cwd=WORKSPACE,start_new_session=True)
        write_new(args.output/'owner.json',dict(pid=__import__('os').getpid(),isolation_pid=process.pid,run_id=run_id))
        while process.poll() is None:
            now=time.monotonic()
            if stop_requested_at is not None:
                if interrupt_at is None and now>=min(stop_requested_at+closing_reserve_sec,deadline-1.):
                    event('closing_grace_exhausted',last_progress=last_progress)
                    process.send_signal(signal.SIGINT);interrupt_at=now
                elif interrupt_at is not None and now>=min(interrupt_at+1.,deadline):
                    event('supervisor_force_stopped',last_progress=last_progress)
                    process.kill()
                time.sleep(.03)
                continue
            try:
                storage.validate(args.output,expected=binding)
                if args.gpu_inference_channel:
                    from .gpu_status_input import deliver
                    deliver(args.gpu_inference_channel,physics)
                if stopping:raise InterruptedError('operator_stop')
                sealing_watchdog=supervise_finalization(physics,run_id,last_progress,time.monotonic_ns(),
                    process_rgbd=args.process_rgbd,physical_deadline=physical_deadline,deadline=deadline,
                    closing_reserve_sec=closing_reserve_sec,watchdog=sealing_watchdog,live_observation_clock=True)
                if not published and (physics/'publication_ready.json').exists():
                    tick=time.perf_counter()
                    with (args.output/'package.log').open('x') as package_log:
                        subprocess.run([sys.executable,'-B','-m','simulation_validation.visual_package',
                            '--capture',str(physics),'--output',str(args.output/'package'),
                            '--source','http://192.168.26.129:8766'],cwd=WORKSPACE,
                            stdout=package_log,stderr=subprocess.STDOUT,check=True,timeout=15.)
                    timings['package_sec']=time.perf_counter()-tick
                    tick=time.perf_counter();descriptor=publish(args.publication_pointer,physics,args.output/'package',pubroot)
                    timings['atomic_publication_sec']=time.perf_counter()-tick;published=True
                    event('published',run_id=run_id,descriptor=descriptor)
                    write_new(physics/'measurement_release.json',dict(run_id=run_id,
                        deadline_monotonic_ns=round(physical_deadline*1e9),
                        closing_reserve_sec=closing_reserve_sec))
                    released=True;last_progress_at=time.monotonic()
                if released:
                    if (physics/'progress.json').exists():
                        progress=json.loads((physics/'progress.json').read_text())
                        if progress['real_steps']!=last_progress:
                            last_progress=progress['real_steps'];last_progress_at=time.monotonic()
                    if time.monotonic()-last_progress_at>progress_watchdog_sec and not (physics/'worker_results.json').exists():
                        sealing_watchdog=supervise_finalization(physics,run_id,last_progress,time.monotonic_ns(),
                            process_rgbd=args.process_rgbd,physical_deadline=physical_deadline,deadline=deadline,
                            closing_reserve_sec=closing_reserve_sec,stalled=True,watchdog=sealing_watchdog,
                            progress_timeout_sec=progress_watchdog_sec,live_observation_clock=True)
            except Exception as exc:
                if error is None:
                    error=dict(type=type(exc).__name__,message=str(exc));event('orchestrator_error',error=error)
                    if physics.is_dir() and not (physics/'display_stop.json').exists():
                        write_new(physics/'display_stop.json',dict(run_id=run_id,reason=str(exc)))
                    # A stop file is an explicit shutdown request, not a control
                    # command. First allow the worker to stop stepping and seal
                    # its real records; escalate only when this grace expires.
                    stop_requested_at=time.monotonic()
            time.sleep(.03)
        returncode=process.wait()
    isolation_path=physics/'isolation_result.json';worker_path=physics/'worker_results.json'
    isolation=json.loads(isolation_path.read_text()) if isolation_path.exists() else None
    worker=json.loads(worker_path.read_text()) if worker_path.exists() else None
    if (physics/'latest.json').exists():
        latest=json.loads((physics/'latest.json').read_text())
        if latest['mode']!='finished_mj_step':
            latest.update(mode='finished_mj_step',termination=error or 'worker_exit')
            atomic_replace_json(physics/'latest.json',latest)
    from .result_classification import classify
    status=classify(error,returncode,isolation,worker)
    result=dict(schema=1,run_id=run_id,status=status,error=error,isolation=isolation,
        worker_result=reference(worker_path) if worker else None,physical_rounds=worker['rounds'] if worker else [],
        total_physical_steps=worker['total_physical_steps'] if worker else None,
        publication=json.loads((args.output/'package/publication.json').read_text()) if published else None,
        host_timing=dict(wall_sec=time.monotonic()-began,closing_reserve_sec=closing_reserve_sec,**timings),success=None,grasp_status='BLOCKED',
        hardware_connected=False,windows_native_render_verified=False,auto_retry=False)
    write_new(args.output/'results.json',result)
    (args.output/'analysis_summary.md').write_text('A 动态组件实测：'+status+'；success=null，抓取 BLOCKED。\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    event('orchestrator_finished',status=status);events.close();lock.close()
    print(json.dumps(dict(run_id=run_id,status=status,steps=result['total_physical_steps'],results=str(args.output/'results.json')),ensure_ascii=False))
    return 0 if status=='completed_component_measurement' else 1


if __name__=='__main__':raise SystemExit(main())
