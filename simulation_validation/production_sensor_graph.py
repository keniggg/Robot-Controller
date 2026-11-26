"""Original production nodes consuming only real virtual sensor messages.

The default remains a sensor/planning diagnostic. Explicit experiments may
bind a local measured-feedback executor and independently qualified twin.
No object world truth or live model/data handle is passed to this class.
Physics source time and wall timing remain separately disclosed.
"""
import json
import faulthandler
import os
from pathlib import Path
import time

from .evidence import reference,write_new,plain
from .async_transport import AsyncTransport
from .production_composition_probe import SOURCES
from .replay import original_module
from .transport import UnavailableBoundary
from .virtual_feedback import VirtualFeedback
from .production_candidate_loader import audit_status as production_candidate_audit_status


class ProductionSensorGraph:
    def __init__(self,config_record,output,meta,arrays,model_sha256,native_build=None,orientation_policy='original',
                 virtual_execution=False,initial_targets=None,timestep_sec=None,
                 twin_scene_manifest=None,twin_qualification=None,initial_contact_variant=False,
                 contact_validation_order='original',feedback_model='continuous',planning_after_sim_sec=0.,
                 initial_target_policy='original',candidate_height_policy='original',prediction_budget_stop=False,
                 rgb_search_policy='original',gpu_inference_channel=None,message_latency_ms=0.,
                 closure_phase_qualification=None,phase_robot_signature=None,pixel_dedup_compute=False,
                 observation_search_process=False,exact_prefix_derivative_proof=False,
                 parallel_observation_directions=False,graph_connection_delivery=False,graph_source_speed_profiles=False,
                 task_clock_mode='wall',actuation_response_candidate=False,reference_write_barrier_candidate=False,
                 contact_geometry_baseline_candidate=False,post_commit_stationary_candidate=False,
                 contact_linear_tolerance_candidate=False,arm_write_barrier_candidate=False,
                 quiesce_idle_drain_candidate=False,closure_endpoint_handshake_candidate=False,
                 completion_source_poll_candidate=False,prepare_delivery_candidate=False):
        from . import production_candidate_loader as production_candidate
        self.production_candidate_binding = None
        self.production_candidate_import = None
        if production_candidate.selected():
            if not (closure_phase_qualification and virtual_execution and task_clock_mode == 'physics'):
                raise ValueError('production candidate requires qualified isolated physical-time closure task')
            if contact_geometry_baseline_candidate:
                raise ValueError('ordinary production candidate and old baseline derivative are mutually exclusive')
        from .actuation_response_candidate import validate_scope
        validate_scope(actuation_response_candidate,qualified_phase=bool(closure_phase_qualification),
                       virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .reference_write_barrier import validate_scope as validate_reference_write_barrier
        validate_reference_write_barrier(reference_write_barrier_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .arm_write_barrier_candidate import validate_scope as validate_arm_write_barrier
        validate_arm_write_barrier(arm_write_barrier_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .quiesce_idle_drain_candidate import validate_scope as validate_quiesce_idle_drain
        validate_quiesce_idle_drain(quiesce_idle_drain_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .prepare_delivery_candidate import validate_scope as validate_prepare_delivery
        validate_prepare_delivery(prepare_delivery_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .contact_linear_tolerance_candidate import validate_scope as validate_contact_linear_tolerance
        validate_contact_linear_tolerance(contact_linear_tolerance_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .post_commit_stationary_candidate import validate_scope as validate_post_commit_stationary
        validate_post_commit_stationary(post_commit_stationary_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .completion_source_poll import validate_scope as validate_completion_source_poll
        validate_completion_source_poll(completion_source_poll_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        from .contact_geometry_baseline_candidate import validate_scope as validate_contact_geometry_baseline
        validate_contact_geometry_baseline(contact_geometry_baseline_candidate,
            qualified_phase=bool(closure_phase_qualification),
            virtual_execution=virtual_execution,task_clock=task_clock_mode)
        if task_clock_mode not in ('wall','physics') or (task_clock_mode=='physics' and not (
                closure_phase_qualification and virtual_execution)):
            raise ValueError('physical task clock requires independent qualified closure phase')
        self.task_clock_mode=task_clock_mode
        if type(graph_source_speed_profiles) is not bool or (graph_source_speed_profiles and not (closure_phase_qualification and virtual_execution)):
            raise ValueError('source speed profiles require explicit isolated closure execution')
        if type(graph_connection_delivery) is not bool or (graph_connection_delivery and not closure_phase_qualification):
            raise ValueError('independent connections require explicit isolated closure phase')
        if parallel_observation_directions and not (observation_search_process and closure_phase_qualification):
            raise ValueError('parallel observation requires explicit qualified phase and search process')
        import numpy as np
        import cv2
        from tf.transformations import quaternion_from_matrix
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image,JointState
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        from trajectory_msgs.msg import JointTrajectory
        self.np=np;self.quaternion=quaternion_from_matrix;self.bridge=CvBridge()
        self.output=Path(output);self.output.mkdir();self.nodes={};self.rejections=[]
        # Constructing the original class does not execute its __main__ block.
        # Restore the production entrypoint's OpenCV scheduling before any
        # node callback starts. This changes no image, gate or physics value.
        before_threads=cv2.getNumThreads()
        cv2.setNumThreads(1)
        write_new(self.output/'source_runtime_initialization.json',dict(
            source=reference(Path(SOURCES[0][3])),
            setting='cv2.setNumThreads(1)',before_threads=before_threads,
            after_threads=cv2.getNumThreads(),
            scope='original perception __main__ initialization omitted by class import',
            clocks_or_gates_changed=False))
        self.message_log=(self.output/'messages.jsonl').open('x',buffering=1)
        self.preflight_log=(self.output/'observation_preflight.jsonl').open('x',buffering=1)
        self.sensor_delivery_log=(self.output/'sensor_delivery.jsonl').open('x',buffering=1)
        from .sensor_delivery import BracketedSensorDelivery
        self.sensor_delivery=BracketedSensorDelivery(lambda row:self.sensor_delivery_log.write(
            json.dumps(dict(row,received_monotonic_ns=time.monotonic_ns()))+'\n'))
        self.first_perception_loss=None;self.terminal_target_loss=None
        self.frame_count=0;self.next_feedback=0.;self.last_sensor_stamp=None;self.requested=False
        self.poll_count=0;self.next_poll=0.;self.start_response=None
        self.start_requested=False;self.task_event_count=0
        self.attempt=None
        self.task_events=[]
        self.planning_completed_at=None
        self.received=[];self.source_record=reference(config_record);self.closed=False
        self.parameter_source=json.loads(Path(config_record).read_bytes())['parameters']
        self.planning_after_sim_sec=float(planning_after_sim_sec)
        if not 0.<=self.planning_after_sim_sec<=600.:
            raise ValueError('finite deferred planning time required')
        if self.planning_after_sim_sec and virtual_execution:
            raise ValueError('recorded observation owner cannot share task actuation')
        params=dict(self.parameter_source);camera=dict(meta['camera'])
        parent=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        alias=Path(os.environ['SIMULATION_VALIDATION_OUTPUT_ALIAS'])
        if not os.path.samefile(parent,alias) or parent.stat().st_dev!=alias.stat().st_dev:
            raise RuntimeError('isolated output alias does not bind the verified SSD output')
        audit_output=alias/self.output.relative_to(parent)
        intrinsics=dict(camera,model='none',coeffs=[0.]*5)
        intrinsics.pop('depth_scale',None)
        mount=arrays['T_tool_camera_link'];quat=self.quaternion(mount).tolist()
        delta={
            '/grasp_6d/remote/gate_audit_output_path':str(audit_output/'planning_audit.json'),
            '/mujoco_digital_twin/audit_output_path':str(audit_output/'twin_audit.json'),
            '/gui/joint_direct_mode':False,
            '/grasp_mode_router/initial_mode':'unknown',
            '/grasp_mode_router/initial_strategy':'observe_return',
            '/camera/pair_rectification':{'enabled':False},
            '/camera/intrinsics_source':'ideal_mujoco_pinhole',
            '/camera/model':'none','/camera/coeffs':[0.]*5,
            '/camera/runtime_profile':dict(device='isolated_mujoco_3.2.3',
                geometry_intrinsics_source='ideal_mujoco_pinhole',geometry_intrinsics=intrinsics,
                color_intrinsics=intrinsics,native_depth_intrinsics=intrinsics,
                alignment='same_virtual_pinhole',depth_scale_m_per_unit=camera['depth_scale'],
                geometry_activation_stamp_ns=meta['stamp_ns']),
            '/handeye/translation_xyz':mount[:3,3].tolist(),'/handeye/rotation_xyzw':quat,
        }
        delta.update({'/camera/'+name:value for name,value in camera.items()})
        # Replace the sensor-formation description, not the perception gates.
        # A virtual ideal pinhole has neither SDK distortion nor padded pixels.
        for key in list(params):
            if key.startswith('/camera/pair_rectification/'):del params[key]
        params.update(delta)
        if not 0.<=message_latency_ms<=1000.:raise ValueError('bounded simulated message latency required')
        transport=AsyncTransport
        if graph_connection_delivery:
            from .connection_transport import ConnectionTransport
            transport=ConnectionTransport
        task_clock_options={}
        if task_clock_mode=='physics':
            task_clock_options=dict(task_clock_binding=dict(source_epoch_ns=meta['stamp_ns'],
                monotonic_origin_ns=time.monotonic_ns()),task_clock_output=self.output/'task_clock')
        self.bus=transport(params,meta['stamp_ns'],
            minimum_delivery_delay_ns=round(message_latency_ms*1e6),**task_clock_options).install()
        # Install ordinary candidate modules only after the local ROS transport
        # exists and before evaluator/gateway imports can capture original code.
        self.production_candidate_binding = production_candidate.install_from_manifest()
        self.production_candidate_import = production_candidate.import_receipt()
        self.buslogs=self.bus.logs
        self.epoch=meta['stamp_ns'];self.run_id=meta['run_id'];self.restore=[]
        self.native=None;self.diagnostics=None;self.twin_boundary=None;self.execution=None
        self.perception_process=None
        self.initial_contact_restore=None;self.initial_contact_variant=initial_contact_variant
        self.validation_order_restore=None;self.contact_validation_order=contact_validation_order
        self.feedback_model=feedback_model
        self.initial_target_policy=initial_target_policy
        self.candidate_height_policy=candidate_height_policy
        self.rgb_search_policy=rgb_search_policy
        self.candidate_height_restore=None
        self.prediction_budget_restore=None
        self.closure_phase_restore=None;self.closure_endpoint=None
        self.endpoint_handoff=None;self.original_start_plan_id=None
        self.contact_linear_tolerance_restore=None
        self.contact_linear_tolerance_candidate=contact_linear_tolerance_candidate
        self.post_commit_stationary_restore=None
        self.post_commit_stationary_candidate=post_commit_stationary_candidate
        self.completion_source_poll_restore=None
        self.completion_source_poll_candidate=completion_source_poll_candidate
        self.contact_geometry_baseline_restore=None
        self.contact_geometry_baseline_candidate=contact_geometry_baseline_candidate
        self.arm_write_barrier_restore=None
        self.arm_write_barrier_candidate=arm_write_barrier_candidate
        self.quiesce_idle_drain_restore=None
        self.quiesce_idle_drain_candidate=quiesce_idle_drain_candidate
        self.prepare_delivery_restore=None
        self.prepare_delivery_candidate=prepare_delivery_candidate
        if type(closure_endpoint_handshake_candidate) is not bool or (closure_endpoint_handshake_candidate and not (closure_phase_qualification and virtual_execution and task_clock_mode=='physics' and graph_connection_delivery)):
            raise ValueError('explicit qualified source-clock endpoint handoff scope required')
        self.closure_endpoint_handshake_candidate=closure_endpoint_handshake_candidate
        self.task_state_schedule=None
        self.pixel_dedup_restore=None
        self.observation_process_restore=None
        self.prefix_proof_restore=None
        self.variant_restore=None;self.orientation_policy=orientation_policy
        from alicia_flexible_grasp.vision.remote_grasp6d_client import RemoteGrasp6DClient
        self.restore.append((RemoteGrasp6DClient,'_request_bytes',RemoteGrasp6DClient._request_bytes))
        def unavailable_http(client,path,data):
            self.rejections.append(dict(boundary='external_prediction',path=path,stamp_ns=self.bus.now_ns))
            raise RuntimeError('SIMULATION_EXTERNAL_PREDICTOR_UNAVAILABLE')
        self.gpu_channel=None
        if gpu_inference_channel:
            from .gpu_channel import CudaChannel
            self.gpu_channel=CudaChannel(gpu_inference_channel,self.output.parent,self.run_id,model_sha256)
            channel=self.gpu_channel
            RemoteGrasp6DClient._request_bytes=lambda client,path,data:channel.request_bytes(client,path,data)
        else:RemoteGrasp6DClient._request_bytes=unavailable_http
        from .twin_boundary import IsolatedTwinBoundary
        evaluator=None
        if twin_qualification and closure_phase_qualification:
            raise ValueError('one prediction acceptance scope required')
        if bool(twin_scene_manifest)!=bool(twin_qualification or closure_phase_qualification):
            raise ValueError('qualified twin requires immutable scene and acceptance proof')
        if closure_phase_qualification:
            from .closure_phase import evaluator_class
            evaluator=evaluator_class()(scene_manifest=reference(twin_scene_manifest),
                parameter_record=reference(config_record),qualification_record=reference(closure_phase_qualification))
            if evaluator.binding['robot_sha256']!=phase_robot_signature:
                raise ValueError('phase-qualified robot/support/camera differs from this physical session')
        elif twin_qualification:
            from .a_twin_evaluator import ADynamicTwinEvaluator
            evaluator=ADynamicTwinEvaluator(scene_manifest=reference(twin_scene_manifest),
                parameter_record=reference(config_record),qualification_record=reference(twin_qualification))
            if evaluator.model_ref['sha256']!=model_sha256:
                raise ValueError('qualified prediction robot model differs from this physical session')
        self.twin_boundary=IsolatedTwinBoundary(self.output/'twin_boundary',self.bus,self.rejections,
            evaluator=evaluator,process_isolation=True,closure_phase=bool(closure_phase_qualification))
        import moveit_commander
        self.restore.append((moveit_commander,'roscpp_initialize',moveit_commander.roscpp_initialize))
        def unavailable_moveit(*a,**kw):
            self.rejections.append(dict(boundary='moveit_transport',stamp_ns=self.bus.now_ns))
            raise RuntimeError('PROCESS_LOCAL_MOVEIT_PATH_BACKEND_NOT_IMPLEMENTED')
        if native_build:
            from .native_commander import NativeCommander
            self.native=NativeCommander(self.bus,native_build,config_record,self.output/'native_moveit',20261105)
        else:moveit_commander.roscpp_initialize=unavailable_moveit
        if orientation_policy=='contact_first':
            from .orientation_variant import install
            self.variant_restore=install(self.output/'orientation_variant',params)
        try:
            self.driver=VirtualFeedback(self.bus,params,self.output,self.run_id,model_sha256,
                measurement_model=feedback_model,actuation_response_candidate=actuation_response_candidate)
            if virtual_execution:
                if self.native is None or initial_targets is None or timestep_sec is None:
                    raise ValueError('virtual execution requires planner, initialized joint targets and actual timestep')
                from .virtual_execution import VirtualExecution
                self.execution=VirtualExecution(self.bus,params,self.output/'virtual_execution',self.driver,
                    initial_targets,timestep_sec,reference_write_barrier_candidate=reference_write_barrier_candidate,
                    arm_write_barrier_candidate=arm_write_barrier_candidate)
                self.native.bind_execution(self.execution)
            if contact_validation_order=='terminal_first':
                from .validation_order_variant import install
                self.validation_order_restore=install(self.output/'validation_order_variant',enabled=True)
            elif contact_validation_order!='original':
                raise ValueError('unknown contact validation order')
            for key,name,klass,path,remaps in SOURCES:
                if key=='perception':
                    from .perception_process import PerceptionProcess
                    self.perception_process=PerceptionProcess(self.bus,self.output/'perception_process',
                        initial_target_policy,rgb_search_policy=rgb_search_policy)
                    self.nodes[key]=self.perception_process
                    continue
                with self.bus.node('/'+name,remaps):
                    module=original_module('_simulation_original_'+name,path)
                    self.bus.bind_module_clocks();self.nodes[key]=getattr(module,klass)()
            if self.production_candidate_binding is not None:
                actual_gateway = production_candidate.verify_gateway(self.nodes['gateway'])
                write_new(self.output/'production_candidate_gateway_import.json', dict(
                    binding=self.production_candidate_binding,
                    import_receipt=self.production_candidate_import,
                    actual_gateway=actual_gateway,
                    old_contact_geometry_baseline_candidate=False,
                    module_import_is_not_execution_proof=True))
            if graph_source_speed_profiles:
                from .execution_speed_profile import GatewaySpeedProfiles
                self.execution.speed_profiles=GatewaySpeedProfiles(self.nodes['gateway'],params)
            if task_clock_mode=='physics':
                from .task_state_schedule import TaskStateSchedule
                self.task_state_schedule=TaskStateSchedule(self.nodes['task'],self.bus,
                    self.output/'task_state_schedule')
            if contact_linear_tolerance_candidate:
                from .contact_linear_tolerance_candidate import install
                self.contact_linear_tolerance_restore=install(
                    self.output/'contact_linear_tolerance_candidate',enabled=True,
                    qualified_phase=bool(closure_phase_qualification),
                    virtual_execution=virtual_execution,task_clock=task_clock_mode)
            if post_commit_stationary_candidate:
                from .post_commit_stationary_candidate import install
                self.post_commit_stationary_restore=install(self.nodes['gateway'],
                    self.output/'post_commit_stationary_candidate',enabled=True,
                    qualified_phase=bool(closure_phase_qualification),
                    virtual_execution=virtual_execution,task_clock=task_clock_mode)
            if completion_source_poll_candidate:
                from .completion_source_poll import install
                self.completion_source_poll_restore=install(self.nodes['gateway'],
                    self.output/'completion_source_poll',enabled=True,
                    qualified_phase=bool(closure_phase_qualification),
                    virtual_execution=virtual_execution,task_clock=task_clock_mode,
                    real_wall_budget_sec=30.)
            if contact_geometry_baseline_candidate:
                from .contact_geometry_baseline_candidate import install
                self.contact_geometry_baseline_restore=install(self.nodes['gateway'],
                    self.output/'contact_geometry_baseline_candidate',enabled=True,
                    qualified_phase=bool(closure_phase_qualification),
                    virtual_execution=virtual_execution,task_clock=task_clock_mode)
            if closure_phase_qualification:
                if arm_write_barrier_candidate:
                    from .arm_write_barrier_candidate import install
                    self.arm_write_barrier_restore=install(self.nodes['gateway'],self.execution,
                        self.output/'arm_write_barrier_candidate',enabled=True,
                        qualified_phase=bool(closure_phase_qualification),
                        virtual_execution=virtual_execution,task_clock=task_clock_mode)
                if quiesce_idle_drain_candidate:
                    from .quiesce_idle_drain_candidate import install
                    self.quiesce_idle_drain_restore=install(self.nodes['gateway'],
                        self.output/'quiesce_idle_drain_candidate',enabled=True,
                        qualified_phase=bool(closure_phase_qualification),
                        virtual_execution=virtual_execution,task_clock=task_clock_mode)
                if prepare_delivery_candidate:
                    from .prepare_delivery_candidate import install
                    self.prepare_delivery_restore=install(self.nodes['gateway'],self.execution,
                        self.output/'prepare_delivery_candidate',enabled=True,
                        qualified_phase=bool(closure_phase_qualification),
                        virtual_execution=virtual_execution,task_clock=task_clock_mode)
                from .closure_phase_adapter import install
                self.closure_phase_restore=install(self,params,self.output/'closure_phase')
                if closure_endpoint_handshake_candidate:
                    from .closure_endpoint_handoff import ClosureEndpointHandoff
                    self.endpoint_handoff=ClosureEndpointHandoff(self,self.output/'closure_endpoint_handoff')
            if exact_prefix_derivative_proof:
                if not closure_phase_qualification:
                    raise ValueError('exact prefix proof requires explicit independent closure phase')
                from .prefix_derivative_proof import install
                self.prefix_proof_restore=install(self.output/'prefix_derivative_proof.json')
            if initial_contact_variant:
                from .initial_contact_variant import install
                self.initial_contact_restore=install(self.nodes['remote'],self.output/'initial_contact_variant',enabled=True)
            if pixel_dedup_compute:
                from .pixel_dedup_compute import install
                self.pixel_dedup_restore=install(self.output/'pixel_dedup_compute.json')
            if observation_search_process:
                if parallel_observation_directions:
                    if not closure_phase_qualification:
                        raise ValueError('parallel direction scheduling requires independent closure phase')
                    from .parallel_observation_search import ParallelObservationSearchProcess as ObservationSearchProcess
                else:
                    from .observation_search_process import ObservationSearchProcess
                process=ObservationSearchProcess(self.output/'observation_search_worker',
                    params['/robot_description'],pixel_dedup=pixel_dedup_compute)
                self.observation_process_restore=process.install()
            from .planning_diagnostics import PlanningDiagnostics
            self.diagnostics=PlanningDiagnostics(self.bus,self.output/'planning_diagnostics',self.nodes['remote'])
            remote=self.nodes['remote']
            if prediction_budget_stop:
                from .prediction_budget_stop import install
                self.prediction_budget_restore=install(remote,self.output/'prediction_budget_stop',enabled=True,
                    clock=self.bus.task_clock.monotonic if self.bus.task_clock else time.monotonic,
                    clock_domain='actual_physics_source' if self.bus.task_clock else 'host_monotonic')
            if candidate_height_policy=='palm_clearance':
                from .candidate_height import install
                self.candidate_height_restore=install(remote,self.output/'candidate_height',enabled=True)
            elif candidate_height_policy!='original':
                raise ValueError('unknown candidate height policy')
            preflight=remote._maybe_prepare_observation_from_contact_geometry
            def observed_preflight(ticket,snapshot,geometry,transform,candidates,diagnostics):
                began=time.perf_counter();row=dict(source_stamp_ns=snapshot.stamp_ns,
                    request_id=ticket.request_id,near_field=remote.near_field_planning_active,
                    phase=remote._observe_return_phase,paused=remote._observe_return_paused,
                    diagnostic_only=remote._observe_return_diagnostic_observation_only,
                    session_present=remote._observe_return_session is not None,
                    geometry_ok=geometry.ok,tabletop_candidate_count=len(candidates),
                    tabletop_diagnostics=plain(diagnostics),
                    fused_surface_type=type(getattr(remote,'_near_field_fused_surface',None)).__name__,
                    reference_view_type=type(getattr(remote,'_near_field_reference_view',None)).__name__)
                try:
                    result=preflight(ticket,snapshot,geometry,transform,candidates,diagnostics)
                    row['returned']=bool(result);return result
                except BaseException as exc:
                    row['exception']=repr(exc);raise
                finally:
                    row['wall_sec']=time.perf_counter()-began
                    self.latest_observation_preflight=dict(row)
                    self.preflight_log.write(json.dumps(row,ensure_ascii=False)+'\n')
            remote._maybe_prepare_observation_from_contact_geometry=observed_preflight
            with self.bus.node('/isolated_virtual_camera'):
                self.color=self.bus.publisher(params['/camera/color_topic'],Image)
                self.depth=self.bus.publisher(params['/camera/depth_topic'],Image)
                self.tf=self.bus.publisher('/tf',TFMessage)
                self.static_tf=self.bus.publisher('/tf_static',TFMessage,latch=True)
            self.static_tf.publish(TFMessage([self.transform('tool0','camera_link',mount,self.epoch)]))
            self.observed_robot_tf=None
            if feedback_model=='sdk_encoder':
                from .observed_robot_tf import ObservedRobotTf
                self.observed_robot_tf=ObservedRobotTf(self.bus,params['/robot_description'],self.output/'observed_robot_tf')
            with self.bus.node('/isolated_execution_boundary'):
                if self.execution is None:
                    self.bus.subscriber('/joint_commands',JointState,self.deny_actuation)
                    self.bus.subscriber('/alicia_controller/command',JointTrajectory,self.deny_actuation)
                for topic in ('/perception/unknown/detector_status','/grasp_6d/status','/grasp_mode/status','/grasp/task_event'):
                    self.bus.subscriber(topic,String,lambda msg,topic=topic:self.record_message(topic,msg))
            self.bus.drain()
            write_new(self.output/'configuration_criteria.json',dict(schema=1,run_id=self.run_id,
                parameter_record=self.source_record,process_local_delta=delta,
                interface_keys=sorted(arrays),object_truth_passed=False,safety_gate_overrides={},
                input_scope='actual MuJoCo RGB-D, measured joints, fixed camera mount and source timestamps',
                sensor_delivery_model='hold actual rendered packet until actual accepted feedback brackets its unchanged capture stamp; initial unbracketable captures logged separately',
                minimum_publication_delivery_latency_ms=message_latency_ms,
                graph_connection_delivery=graph_connection_delivery,
                graph_source_speed_profiles=graph_source_speed_profiles,
                latency_scope='queued message transport only; original header bytes unchanged; only actual physics advances source time; no hardware latency calibration claimed',
                real_time_sensor_delivery_qualified=False,
                task_clock_mode=task_clock_mode,
                contact_geometry_baseline_candidate=contact_geometry_baseline_candidate,
                production_candidate_binding=self.production_candidate_binding,
                production_candidate_import=self.production_candidate_import,
                post_commit_stationary_candidate=post_commit_stationary_candidate,
                contact_linear_tolerance_candidate=contact_linear_tolerance_candidate,
                arm_write_barrier_candidate=arm_write_barrier_candidate,
                quiesce_idle_drain_candidate=quiesce_idle_drain_candidate,
                prepare_delivery_candidate=prepare_delivery_candidate,
                closure_endpoint_handshake_candidate=closure_endpoint_handshake_candidate,
                completion_source_poll_candidate=completion_source_poll_candidate,
                real_time_performance_accepted=False,
                clock_scope=('original Python task/perception and C++ reference clocks follow actual physics; adapter watchdogs and recorders stay real'
                    if task_clock_mode=='physics' else 'ROS source time from actual physics; real monotonic/performance clocks'),
                perception_process_isolated=True,
                initial_target_policy=initial_target_policy,
                candidate_height_policy=candidate_height_policy,
                rgb_search_policy=rgb_search_policy,
                gpu_inference_channel=reference(gpu_inference_channel) if gpu_inference_channel else None,
                prediction_budget_stop=bool(prediction_budget_stop),
                real_time_latency_qualified=False,
                calibration_scope='supplied fixed T_tool_camera and ideal virtual pinhole; no new hardware calibration',
                native_planner_build=reference(native_build) if native_build else None,
                orientation_policy=orientation_policy,
                physical_model_sha256=model_sha256,hardware_connected=False,
                execution_backend_available=self.execution is not None,
                execution_backend_physical_qualification=False,
                initial_contact_variant=initial_contact_variant,
                contact_validation_order=contact_validation_order,
                feedback_model=feedback_model,
                dynamic_tf_source=('accepted joint message FK at original feedback stamps; tf2 interpolation'
                    if self.observed_robot_tf is not None else 'ideal physical camera packet transform'),
                twin_scene_manifest=reference(twin_scene_manifest) if twin_scene_manifest else None,
                twin_qualification=reference(twin_qualification) if twin_qualification else None,
                closure_phase_qualification=reference(closure_phase_qualification) if closure_phase_qualification else None))
            self.bus.start_async()
            from .production_attempt import ProductionAttempt
            self.attempt=ProductionAttempt(self.bus,self.output/'original_attempt',
                lambda plan_id:(setattr(self,'start_requested',True),setattr(self,'original_start_plan_id',str(plan_id))),
                lambda response:setattr(self,'start_response',response))
            # Execute the original spin loop, including its original waiting
            # and polling behavior. Rate/sleep are transport-time boundaries.
            def remote_spin():
                with self.bus.node('/mode_aware_remote_grasp6d'):self.nodes['remote'].spin()
            self.bus.launch('original-remote-spin',remote_spin)
        except BaseException:
            self.close();raise

    def transform(self,parent,child,matrix,stamp_ns):
        from geometry_msgs.msg import TransformStamped
        t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child
        t.header.stamp=self.bus.rospy.Time(stamp_ns//10**9,stamp_ns%10**9)
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,matrix[:3,3])
        q=self.quaternion(matrix)
        t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q)
        return t

    def deny_actuation(self,message):
        self.rejections.append(dict(boundary='virtual_execution_unimplemented',stamp_ns=self.bus.now_ns))
        raise UnavailableBoundary('VIRTUAL_TRAJECTORY_CONTROLLER_NOT_IMPLEMENTED')

    def next_command(self,sim_time,real_steps):
        handoff=getattr(self,'endpoint_handoff',None)
        if self.closure_endpoint is not None and handoff is None:
            raise UnavailableBoundary('SIMULATION_CLOSURE_ENDPOINT_REQUESTED')
        if handoff is not None:handoff.before_next(sim_time,real_steps)
        if self.execution is None:return None
        value=self.execution.next_command(sim_time,real_steps)
        if handoff is not None:handoff.verify_command(value)
        return value

    def commit_written(self,actual_targets,sim_time,real_steps):
        if self.execution is not None:
            self.execution.commit_written(actual_targets,sim_time,real_steps)

    def record_message(self,topic,message):
        row=dict(topic=topic,data=message.data,stamp_ns=self.bus.now_ns)
        self.received.append(row);self.message_log.write(json.dumps(row,ensure_ascii=False)+'\n')
        if topic=='/grasp/task_event':
            self.task_event_count+=1;self.task_events.append(json.loads(message.data))
        if topic=='/perception/unknown/detector_status':
            status=json.loads(message.data)
            if self.first_perception_loss is None and status.get('first_loss'):
                self.first_perception_loss=dict(received_source_ns=self.bus.now_ns,status=status)
                write_new(self.output/'first_perception_loss.json',self.first_perception_loss)
            if status.get('detail')=='target_lost_requires_new_generation':
                self.terminal_target_loss=status

    def update(self,positions,velocities,sim_time,real_steps,held_command,packet,command_sim_time=None,
               *,physical_aperture_m=None):
        handoff=getattr(self,'endpoint_handoff',None)
        if self.closure_endpoint is not None and handoff is None:
            raise UnavailableBoundary('SIMULATION_CLOSURE_ENDPOINT_REQUESTED')
        from tf2_msgs.msg import TFMessage
        from alicia_flexible_grasp_supervisor.srv import TriggerZero
        stamp=self.epoch+round(sim_time*1e9)
        self.bus.advance(stamp,run_timers=False)
        if self.perception_process:self.perception_process.advance()
        if sim_time+1e-12>=self.next_feedback:
            before_accepted=self.driver.accepted
            self.driver.observe(positions,velocities,stamp,real_steps,held_command,
                self.epoch+round(command_sim_time*1e9) if command_sim_time is not None and self.execution is None else None,
                physical_aperture_m=physical_aperture_m)
            if self.driver.accepted>before_accepted:self.sensor_delivery.accept_feedback(stamp)
            self.next_feedback=sim_time+1./self.driver.poll_hz
        if self.execution is not None:self.execution.observe_step(sim_time,real_steps)
        if packet is not None:
            if packet[1]['run_id']!=self.run_id or packet[1]['stamp_ns']>stamp:
                raise ValueError('sensor identity/time mismatch')
            self.sensor_delivery.offer(packet)
        for packet in self.sensor_delivery.ready(stamp):
            arrays,meta=packet
            if meta['run_id']!=self.run_id or meta['stamp_ns']>stamp:raise ValueError('sensor identity/time mismatch')
            if self.last_sensor_stamp!=meta['stamp_ns'] and meta['stamp_ns']>self.epoch:
                if self.observed_robot_tf is None:
                    tool=arrays['T_base_camera_link']@self.np.linalg.inv(arrays['T_tool_camera_link'])
                    self.tf.publish(TFMessage([self.transform('base_link','tool0',tool,meta['stamp_ns'])]))
                for values,encoding,pub in ((arrays['color_bgr'],'bgr8',self.color),(arrays['depth_raw'],'16UC1',self.depth)):
                    msg=self.bridge.cv2_to_imgmsg(values,encoding=encoding)
                    msg.header.stamp=self.bus.rospy.Time(meta['stamp_ns']//10**9,meta['stamp_ns']%10**9)
                    msg.header.frame_id='camera_link';pub.publish(msg)
                self.last_sensor_stamp=meta['stamp_ns'];self.frame_count+=1
        if self.bus.background_failures:
            raise UnavailableBoundary('ASYNC_CALLBACK_FAILED:'+self.bus.background_failures[0]['message'])
        if self.native and getattr(self.native.native,'terminal_failure',None):
            raise UnavailableBoundary('NATIVE_PLANNING_TRANSPORT_FAILED: '+str(self.native.native.terminal_failure))
        if self.terminal_target_loss is not None:
            raise UnavailableBoundary('PRODUCTION_TARGET_RETIRED_REQUIRES_NEW_GENERATION')
        if sim_time<self.planning_after_sim_sec:
            return
        router=self.nodes['router']
        if not self.requested and router.policy.accepting and router.target_receipt>0:
            self.requested=True
            self.attempt.start()
        if any(r['boundary']=='moveit_transport' for r in self.rejections):
            raise UnavailableBoundary('PROCESS_LOCAL_MOVEIT_PATH_BACKEND_NOT_IMPLEMENTED')
        if any(r['boundary']=='A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED' for r in self.rejections):
            raise UnavailableBoundary('A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED')
        if self.native and self.native.execution_rejections:
            raise UnavailableBoundary('VIRTUAL_TRAJECTORY_CONTROLLER_NOT_IMPLEMENTED')
        if handoff is not None:handoff.observe_update(sim_time,real_steps,held_command)
        if self.start_response is not None and not (handoff is not None and handoff.allow_response(self.start_response)):
            raise UnavailableBoundary('ORIGINAL_TASK_RETURNED:'+self.start_response['message'])
        if self.attempt and self.attempt.finished and not (handoff is not None and handoff.allow_finished_attempt()):
            raise UnavailableBoundary(self.attempt.stop_reason())

    def phase(self):
        from alicia_flexible_grasp.grasp.grasp_state_machine import STATE_NAMES
        if not self.start_requested:return 'production_sensor_and_planning_integration'
        return STATE_NAMES.get(getattr(self.nodes.get('task'),'stage',None),'UNKNOWN')

    def status(self):
        task=self.nodes.get('task');router=self.nodes.get('router')
        blockers=[]
        if self.execution is None:blockers.append('虚拟轨迹执行器尚未接通')
        if self.twin_boundary is not None and not self.twin_boundary.available:
            blockers.append('A 动态预测评估尚未完成独立资格验证')
        blockers.append('尚未完成完整任务及实机一致性验收')
        from .planning_progress import planning_progress
        progress=planning_progress(self.diagnostics,self.twin_boundary,bool(task and task.active))
        return dict(kind='production_sensor_graph',current_phase=self.phase(),
            summary=(('原生产状态机与虚拟执行器接线实验；运动仍须通过全部原检查' if self.execution else
                '真实生产节点接收虚拟 RGB-D／关节；当前仅运行感知与规划')+
                ('；仿真初始选择策略：视野内部唯一候选' if self.initial_target_policy=='unique_interior' else '')+
                ('；仿真候选高度策略：避开夹掌干涉后重检' if self.candidate_height_policy=='palm_clearance' else '')+
                ('；RGB 裁剪实验：仅边界拒绝后使用本帧测量几何' if self.rgb_search_policy=='same_frame_measured_prism' else '')+
                '；'+progress['label']),
            planning_progress=progress,
            autonomous_grasp_started=bool(task and task.active),task_stage=getattr(task,'stage',None),
            sensor_frames=self.frame_count,planning_requested=self.requested,
            planning_poll_count=None,
            mode_status=getattr(router,'last_status',None),hardware_connected=False,
            native_planner_available=bool(self.native),
            virtual_execution_available=self.execution is not None,
            twin_evaluator_available=bool(self.twin_boundary and self.twin_boundary.available),
            orientation_policy=self.orientation_policy,
            initial_contact_variant=self.initial_contact_variant,
            contact_validation_order=self.contact_validation_order,
            feedback_model=self.feedback_model,
            initial_target_policy=self.initial_target_policy,
            candidate_height_policy=self.candidate_height_policy,
            contact_geometry_baseline_candidate=self.contact_geometry_baseline_candidate,
            production_candidate_binding=self.production_candidate_binding,
            production_candidate_import=self.production_candidate_import,
            production_candidate_audit_status=production_candidate_audit_status(),
            post_commit_stationary_candidate=self.post_commit_stationary_candidate,
            contact_linear_tolerance_candidate=self.contact_linear_tolerance_candidate,
            arm_write_barrier_candidate=getattr(self,'arm_write_barrier_candidate',False),
            quiesce_idle_drain_candidate=getattr(self,'quiesce_idle_drain_candidate',False),
            prepare_delivery_candidate=getattr(self,'prepare_delivery_candidate',False),
            closure_endpoint_handshake_candidate=getattr(self,'closure_endpoint_handshake_candidate',False),
            completion_source_poll_candidate=getattr(self,'completion_source_poll_candidate',False),
            rgb_search_policy=self.rgb_search_policy,
            task_start_requested=self.start_requested,task_start_response=self.start_response,
            separate_closure_phase=bool(self.closure_phase_restore),closure_endpoint=self.closure_endpoint,
            original_attempt_entry='ModeAwareGraspRunner.run',
            original_attempt_returncode=self.attempt.returncode if self.attempt else None,
            latest_task_event=self.task_events[-1] if self.task_events else None,blockers=blockers)

    def close(self):
        from alicia_flexible_grasp.grasp.grasp_state_machine import GraspStages
        if self.closed:return
        self.closed=True
        with (self.output/'threads_before_shutdown.txt').open('x') as stack:
            faulthandler.dump_traceback(file=stack,all_threads=True)
        remote=self.nodes.get('remote')
        write_new(self.output/'planner_before_shutdown.json',dict(
            phase=getattr(remote,'_observe_return_phase',None),
            worker_busy=getattr(remote,'_stream_worker_busy',None),
            worker_alive=bool(getattr(remote,'_stream_worker',None) and remote._stream_worker.is_alive()),
            pipeline_metrics=plain(list(getattr(remote,'pipeline_metrics',[]))),
            pipeline_counters=plain(getattr(remote,'_pipeline_counters',{})),
            last_error=getattr(remote,'last_error',None),
            observed_first_failure_is_not_grasp_failure=True))
        write_new(self.output/'pre_shutdown_snapshot.json',dict(status=self.status(),
            transport_rejections=self.rejections,background_failures=self.bus.background_failures,
            service_calls=self.bus.calls,shutdown_completed=False))
        # Stop new/in-flight local queries before source shutdown callbacks
        # join their workers. Never restore network-backed interfaces inside
        # this disposable physics process, including on incomplete shutdown.
        self.bus.stop_requested=True
        if self.gpu_channel:self.gpu_channel.close()
        if self.native:self.native.native.request_stop()
        if self.perception_process:self.perception_process.close()
        try:self.bus.close(restore=False)
        finally:
            if getattr(self,'endpoint_handoff',None):
                self.endpoint_handoff.restore_capture()
                if self.closure_phase_restore:self.closure_phase_restore()
            if getattr(self,'prepare_delivery_restore',None):self.prepare_delivery_restore()
            if getattr(self,'quiesce_idle_drain_restore',None):self.quiesce_idle_drain_restore()
            if getattr(self,'arm_write_barrier_restore',None):self.arm_write_barrier_restore()
            if getattr(self,'completion_source_poll_restore',None):self.completion_source_poll_restore()
            if self.post_commit_stationary_restore:self.post_commit_stationary_restore()
            if self.contact_linear_tolerance_restore:self.contact_linear_tolerance_restore()
            if self.contact_geometry_baseline_restore:self.contact_geometry_baseline_restore()
            if self.attempt:self.attempt.close()
            if self.task_state_schedule:self.task_state_schedule.close()
            if self.candidate_height_restore:self.candidate_height_restore()
            if self.prediction_budget_restore:self.prediction_budget_restore()
            if self.diagnostics:self.diagnostics.close()
            if self.observation_process_restore:self.observation_process_restore()
            if self.prefix_proof_restore:self.prefix_proof_restore()
            if self.pixel_dedup_restore:self.pixel_dedup_restore()
            if self.twin_boundary:self.twin_boundary.close(restore=False)
            if self.execution:self.execution.close(restore=False)
            if hasattr(self,'driver'):self.driver.close()
            if self.native:self.native.close(restore=False)
            self.message_log.close()
            self.preflight_log.close()
            self.sensor_delivery_log.close()
        worker=getattr(remote,'_stream_worker',None)
        write_new(self.output/'results.json',dict(schema=1,run_id=self.run_id,status=self.status(),
            shutdown=dict(network_adapters_retained_until_process_exit=True,
                source_worker_alive=bool(worker and worker.is_alive()),
                cancellations=self.bus.shutdown_cancellations),
            accepted_virtual_feedback=getattr(getattr(self,'driver',None),'accepted',0),
            rejected_virtual_feedback=getattr(getattr(self,'driver',None),'rejected',0),
            transport_rejections=self.rejections,service_calls=self.bus.calls,
            unavailable_services=self.bus.unavailable_services,
            background_failures=self.bus.background_failures,
            maximum_pending_messages=self.bus.max_pending_seen,
            first_perception_loss=self.first_perception_loss,
            sensor_packets_pending_at_stop=len(self.sensor_delivery.pending),
            callback_timings=self.bus.callback_timings,
            delivery_wall_sec=self.bus.delivery_wall_ns/1e9,
            connection_delivery=(self.bus.delivery_report() if hasattr(self.bus,'delivery_report') else None),
            received=self.received,logs=self.bus.logs,publications=list(self.bus.publications),
            task_entry_requests=int(self.start_requested),task_entry_response=self.start_response,
            task_event_count=self.task_event_count,
            full_task_trials=int(any(row.get('active') for row in self.task_events)),
            grasp_trials=int(any(row.get('stage')==GraspStages.COMPLIANT_CLOSE for row in self.task_events)),
            original_task_result=self.start_response,
            success=None,hardware_connected=False))
