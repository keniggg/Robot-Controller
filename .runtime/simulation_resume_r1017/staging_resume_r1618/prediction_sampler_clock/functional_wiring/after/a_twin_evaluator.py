"""Isolated, request-derived A prediction; never a copy of the physical world.

The production protocol/score/contact predicates are imported read-only. Only
the confirmed A coordinates and ctrl-only dynamic rollout are adapted here.
An evaluator is not available to the task gate until a separate, hash-bound
qualification has completed real repeatability and collision-negative runs.
"""
import argparse
import ast
from collections import deque
from contextlib import contextmanager
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from .a_dynamic_model import STATIC_MODEL, STATIC_RUN, load_engine
from .evidence import checked_path, plain, reference, write_new
from .isolation import WORKSPACE
from .prediction_records import CODEC_PATH, encode_trace_record


class PredictionStop(RuntimeError):
    def __init__(self, code, reason):
        super().__init__(reason)
        self.code, self.reason = code, reason


class _MeasuredSpan:
    """Reusable single-owner timing span; nested same-name spans are retained."""
    __slots__ = ('samples', 'starts')

    def __init__(self, samples):
        self.samples, self.starts = samples, []

    def __enter__(self):
        self.starts.append(time.perf_counter_ns())

    def __exit__(self, kind, value, traceback):
        self.samples.append(time.perf_counter_ns()-self.starts.pop())


class MeasuredTimings:
    """Wall measurements of actual work, never simulated-time estimates."""
    def __init__(self):
        self.samples = {}
        self.spans = {}

    def add(self, name, nanoseconds):
        self.samples.setdefault(name, []).append(int(nanoseconds))

    def measure(self, name):
        if name not in self.spans:
            self.spans[name] = _MeasuredSpan(self.samples.setdefault(name, []))
        return self.spans[name]

    def report(self, np):
        rows = {}
        for name, values in self.samples.items():
            rows[name] = dict(samples=len(values), total_sec=sum(values)/1e9,
                p50_sec=float(np.percentile(values, 50))/1e9,
                p95_sec=float(np.percentile(values, 95))/1e9, maximum_sec=max(values)/1e9)
        return dict(clock='perf_counter_ns', categories=rows, wait_wall_sec=None,
            wait_reason='scheduler/I/O blocking is included in wall measurements, not independently measured',
            category_overlap='named stages may include separately measured serialization or record I/O',
            untimed_setup_import_and_metadata_overhead_sec=None,
            coverage='explicit timed spans only; record_io metadata helpers may include their own serialization')


def compensated_prediction_curve(positions, timestep, fk, sample, goal):
    """Use the untouched production whole-curve feedforward derivation.

    These are continuous ideal-prediction references, not transmitted SDK
    words, a SourceBiasModel, a physical-reference lease or motion authority.
    The source function owns offset arithmetic, limits and goal invariance.
    """
    from genpy import Duration
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from alicia_flexible_grasp.robot.contact_linear_compensation import compensate_cartesian_path
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    nominal = RobotTrajectory()
    nominal.joint_trajectory.joint_names = list(fk.names)
    for index, q in enumerate(positions):
        stamp = int(round(index*float(timestep)*1e9))
        nominal.joint_trajectory.points.append(JointTrajectoryPoint(
            positions=list(q), time_from_start=Duration(stamp//10**9, stamp%10**9)))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = goal['position_m']
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = goal['quaternion_xyzw']
    original_digest = wire_digest(nominal)
    shifted, evidence = compensate_cartesian_path(nominal, fk, sample, pose)
    if wire_digest(nominal) != original_digest:
        raise PredictionStop('A_TWIN_REFERENCE_MUTATED', 'source compensation changed nominal trajectory')
    if len(shifted.joint_trajectory.points) != len(nominal.joint_trajectory.points):
        raise PredictionStop('A_TWIN_REFERENCE_MUTATED', 'source compensation changed waypoint count')
    for original, command in zip(nominal.joint_trajectory.points, shifted.joint_trajectory.points):
        if any(getattr(original, field) != getattr(command, field)
               for field in ('time_from_start', 'velocities', 'accelerations', 'effort')):
            raise PredictionStop('A_TWIN_REFERENCE_MUTATED', 'source compensation changed timing or derivatives')
    evidence.update(scope='diagnostic_only_continuous_prediction_controller',
        authenticated_mapped_execution=False, source_bias_model_created=False,
        sdk_quantization_simulated=False, nominal_times_and_derivatives_preserved=True,
        nominal_derivative_fields='absent, unchanged source piecewise-linear sampled reference',
        gate_qualification_eligible=False)
    return nominal, shifted, evidence


def request_scene_xml(source_xml, payload):
    """Replace all target truth, including its old pose/inertia, from JSON.

    Robot geometry, materials, servos, numerical options and support material
    are unchanged. The support *pose* is initialized separately from payload.
    No recorded state or image/semantic/object-ID mask is accepted here.
    """
    root = ET.fromstring(source_xml)
    world = root.find('worldbody')
    old = world.find("body[@name='diagnostic_target']") if world is not None else None
    if old is None or old.find("freejoint[@name='diagnostic_target_free']") is None:
        raise ValueError('confirmed A free target is required')
    index = list(world).index(old)
    world.remove(old)
    obj = payload['object_model']
    target = ET.Element('body', name='diagnostic_target', pos='0 0 0', quat='1 0 0 0')
    ET.SubElement(target, 'geom', name='target_obb', type='box',
        size=' '.join(format(float(x)/2., '.17g') for x in obj['size_xyz_m']),
        mass=format(float(obj['mass_kg']), '.17g'),
        friction=' '.join(format(float(x), '.17g') for x in obj['friction']),
        rgba='0.72 0.52 0.28 1')
    ET.SubElement(target, 'freejoint', name='diagnostic_target_free')
    world.insert(index, target)
    return ET.tostring(root, encoding='unicode')


def qualification_binding(model_sha256, parameter_sha256, source_hashes):
    return dict(model_sha256=model_sha256, parameter_sha256=parameter_sha256,
                source_hashes=source_hashes, mujoco_version='3.2.3')


def recorded_server_contract(parameter_record, *, allow_measured_policy_derivation=False):
    """Read the actual recorded local launch chain; never execute/import it."""
    from .simulation_parameter_record import historical_contract_record
    historical_record, derivation_refs = historical_contract_record(parameter_record,
        allow_measured_policy_derivation=allow_measured_policy_derivation)
    parameter_path = checked_path(historical_record)
    parameters = json.loads(parameter_path.read_bytes())['parameters']
    contract_ref = reference(parameter_path.with_name('contract.json'))
    startup_ref = reference(parameter_path.with_name('startup.json'))
    contract = json.loads(checked_path(contract_ref).read_bytes())
    startup = json.loads(checked_path(startup_ref).read_bytes())
    if contract.get('configuration') != historical_record or startup.get('contract') != contract_ref:
        raise ValueError('recorded simulation launch does not bind these parameters')
    wrapper = WORKSPACE/'.runtime/candidate_simulation/run_candidate.py'
    launcher = WORKSPACE/'.runtime/full_startup_candidate/candidate_simulation_startup.py'
    refs = [contract_ref, startup_ref, *derivation_refs]
    for path in (wrapper, launcher):
        ref = reference(path)
        if contract.get('current_sha256', {}).get(str(path)) != ref['sha256']:
            raise ValueError('recorded local simulation source changed: '+str(path))
        refs.append(ref)
    command = startup.get('components', {}).get('simulation', {}).get('command', [])
    if str(launcher) not in command or '--serve' not in command or not startup.get('simulation_ready'):
        raise ValueError('actual recorded local simulation startup is missing')
    tree = ast.parse(wrapper.read_text())
    backend_ages = [ast.literal_eval(k.value) for n in ast.walk(tree) if isinstance(n, ast.Call)
                    for k in n.keywords if k.arg == 'max_snapshot_age_sec']
    http_ages = [ast.literal_eval(n.value) for n in ast.walk(tree) if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Attribute) and t.attr == 'max_snapshot_age_sec' for t in n.targets)]
    launch_tree = ast.parse(launcher.read_text())
    constants = {n.targets[0].id: ast.literal_eval(n.value) for n in launch_tree.body
                 if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name)
                 and n.targets[0].id in ('MANIFEST_SHA', 'URL')}
    manifest_ref = reference(WORKSPACE/'.runtime/candidate_simulation/simulation_manifest.json')
    if manifest_ref['sha256'] != constants.get('MANIFEST_SHA'):
        raise ValueError('recorded startup simulation manifest changed')
    manifest = json.loads(checked_path(manifest_ref).read_bytes())
    effective = manifest['health_bindings']['digital_twin.max_snapshot_age_sec']
    if (backend_ages != [effective] or http_ages != [effective]
            or not math.isfinite(effective) or effective <= 0.
            or manifest['server_url'] != parameters['/mujoco_digital_twin/server_url']
            or manifest['server_url'] != constants.get('URL')):
        raise ValueError('actual recorded backend/HTTP/endpoint contracts disagree')
    refs.append(manifest_ref)
    return dict(max_snapshot_age_sec=effective, sources=refs,
        endpoint=manifest['server_url'], live_health_checked=False,
        provenance='hash-bound recorded local startup, wrapper constructor and HTTP validator',
        derived_simulation_parameters=bool(derivation_refs),
        historical_parameter_record=historical_record)


def accepted_qualification(envelope):
    """Require the outer process audit, which does not exist inside its run."""
    if envelope.get('kind') != 'a_dynamic_twin_acceptance':
        raise ValueError('a completed isolation acceptance envelope is required')
    proof_path = checked_path(envelope['qualification'])
    isolation = json.loads(checked_path(envelope['isolation_result']).read_bytes())
    command = json.loads(checked_path(envelope['command']).read_bytes())
    if (isolation.get('passed') is not True or isolation.get('returncode') != 0
            or isolation.get('source_changed') or isolation.get('import_violations') or isolation.get('boundary_attempts')
            or command.get('output') != str(proof_path.parent)
            or command.get('manifest_sha256') != isolation.get('source_manifest_sha256')):
        raise ValueError('qualification isolation/command audit did not pass')
    argv = command.get('command', [])
    if not any(argv[i:i+3] == ['-m', 'simulation_validation.a_twin_evaluator', 'qualify']
               for i in range(len(argv)-2)):
        raise ValueError('outer command did not execute the finite qualification entry')
    return json.loads(proof_path.read_bytes())


def seal_qualification(run_directory):
    """Host-side evidence sealing only; no imports of MuJoCo/ROS or execution."""
    root = Path(run_directory).resolve(strict=True)
    envelope = dict(schema=1, kind='a_dynamic_twin_acceptance',
        qualification=reference(root/'qualification.json'),
        isolation_result=reference(root/'isolation_result.json'), command=reference(root/'command.json'))
    proof = accepted_qualification(envelope)
    if proof.get('qualified') is not True:
        raise ValueError('prediction qualification did not pass; boundary remains blocked')
    return write_new(root/'accepted_qualification.json', envelope)


class ADynamicTwinEvaluator:
    """No network, no ROS transport, no live MjData or private scene input.

    ``evaluate`` is a diagnostic operation and cannot itself enable a gate.
    The boundary additionally requires ``qualified_for_gate``. All entry
    points require the existing kernel-isolated simulation process.
    """
    def __init__(self, *, scene_manifest, parameter_record, qualification_record=None,
                 allow_measured_policy_derivation=False):
        from . import production_candidate_loader
        self.production_candidate_binding = production_candidate_loader.install_from_manifest()
        self._production_candidate_loader = production_candidate_loader
        self.mj, self.np, self.engine = load_engine()
        self.manifest_ref = dict(scene_manifest)
        self.parameter_ref = dict(parameter_record)
        self.scene = checked_path(self.manifest_ref).parent
        self.manifest = json.loads(checked_path(self.manifest_ref).read_bytes())
        self.params = json.loads(checked_path(self.parameter_ref).read_bytes())['parameters']
        self.server_contract = recorded_server_contract(self.parameter_ref,
            allow_measured_policy_derivation=allow_measured_policy_derivation)
        if (self.manifest.get('source_static_run_id') != STATIC_RUN
                or self.manifest.get('source_static_model_sha256') != STATIC_MODEL
                or self.manifest.get('mujoco_version') != '3.2.3'
                or [self.manifest.get(k) for k in ('nq', 'nv', 'nu')] != [15, 14, 8]
                or self.manifest.get('gripper_max_gap_m') != .05):
            raise ValueError('hash-bound dynamic A manifest required')
        self.model_ref = reference(self.scene/'model.xml')
        if self.model_ref['sha256'] != self.manifest['model_sha256']:
            raise ValueError('A model identity changed')
        # Never read frames.json, a world checkpoint, or a private initial scene.
        self.assets = {}
        for name, expected in self.manifest['files'].items():
            if not name.startswith('assets/'):
                continue
            path = self.scene/name
            if path.resolve().parent != (self.scene/'assets').resolve() or reference(path)['sha256'] != expected:
                raise ValueError('A asset identity/path changed: '+name)
            self.assets[name] = expected
        self.source_xml = (self.scene/'model.xml').read_text()
        self.source_model = self.mj.MjModel.from_xml_path(str(self.scene/'model.xml'))
        from .compiled_model_cache import CompiledModelCache
        self.compiled_models = CompiledModelCache(self.mj.MjModel.from_xml_path)
        # Load pure message schemas once during predictor startup. No ROS
        # transport is created; each request still uses its original deadline.
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        self.backend = self.engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False,
            max_snapshot_age_sec=self.server_contract['max_snapshot_age_sec'])
        self.backend._mujoco = self.mj
        self.lock = threading.Lock()
        from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
        self.arm_names = self.engine.ARM_JOINT_NAMES
        self.fk = SerialUrdfFk(self.params['/robot_description'], self.arm_names)
        palm_fk = SerialUrdfFk(self.params['/robot_description'], self.arm_names, tool='Link6')
        zero = [0.]*6
        self.local_tool = self.np.linalg.inv(palm_fk(zero)) @ self.fk(zero)
        self.source_hashes = {str(p): reference(p)['sha256'] for p in (
            Path(__file__), WORKSPACE/'simulation_validation/twin_boundary.py',
            WORKSPACE/'simulation_validation/prediction_timing.py',
            WORKSPACE/'simulation_validation/exact_bound_cache.py',
            WORKSPACE/'simulation_validation/prediction_display.py',
            WORKSPACE/'simulation_validation/prediction_feedback.py',
            WORKSPACE/'simulation_validation/prediction_records.py',
            WORKSPACE/'simulation_validation/compiled_model_cache.py',
            WORKSPACE/'simulation_validation/simulation_parameter_record.py',
            WORKSPACE/'simulation_validation/process_affinity.py',
            WORKSPACE/'simulation_validation/prediction_process.py',
            WORKSPACE/'simulation_validation/node_pipe.py',
            CODEC_PATH,
            WORKSPACE/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py',
            WORKSPACE/'simulation_validation/trajectory_component.py',
            WORKSPACE/'simulation_validation/a_dynamic_model.py', WORKSPACE/'simulation_validation/evidence.py',
            WORKSPACE/'tools/mujoco_digital_twin_server.py',
            WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/mujoco_digital_twin_client.py',
            *(WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'/name for name in (
                'observation_path_guard.py', 'stationary_following.py', 'following_model.py',
                'contact_linear_compensation.py', 'pregrasp_compensation.py', 'moveit_planner.py')))}
        self.source_hashes.update({r['path']: r['sha256'] for r in self.server_contract['sources']})
        # Retain original source pins as original-file evidence. The actual
        # imported candidate modules, manifest record and loader are additional
        # source identities; old qualification cannot qualify this binding.
        self.source_hashes.update(production_candidate_loader.source_bindings())
        self.binding = qualification_binding(self.model_ref['sha256'], self.parameter_ref['sha256'], self.source_hashes)
        self.qualification_ref = dict(qualification_record) if qualification_record else None
        self._verified_trace_sequences = {}
        self.qualified_for_gate = False
        if qualification_record:
            proof = json.loads(checked_path(qualification_record).read_bytes())
            self.qualified_for_gate = self._validate_qualification(proof)
            if not self.qualified_for_gate:
                raise ValueError('A dynamic twin qualification is incomplete or bound to different sources')

    def _validate_qualification(self, proof):
        self.assert_sources_current()
        proof = accepted_qualification(proof)
        if (proof.get('kind') != 'a_dynamic_twin_qualification' or proof.get('qualified') is not True
                or proof.get('binding') != self.binding or proof.get('hardware_qualified') is not False):
            return False
        cases = proof.get('cases', [])
        if [c.get('role') for c in cases] != ['positive', 'repeat', 'collision_negative']:
            return False
        reports = []
        for case in cases:
            report = json.loads(checked_path(case['result']).read_bytes())
            if report.get('binding') != self.binding:
                return False
            request = json.loads(checked_path(report['request']).read_bytes())
            trace_path = checked_path(report['trace'])
            final = checked_path(report['final_state'])
            if reference(final)['sha256'] != report['final_state_sha256']:
                return False
            # Rehash every byte on every call. Only the pure scan of an exact
            # previously verified immutable trace is reused; source bindings,
            # requests, result fields and the original gate are revalidated.
            key=(str(trace_path), report['trace']['sha256'])
            if key not in self._verified_trace_sequences:
                step_count, previous = 0, 0.
                from .prediction_records import open_prediction_trace
                with open_prediction_trace(trace_path,'rt') as trace:
                    for line in trace:
                        sample = json.loads(line)
                        step_count += 1
                        if sample['step'] != step_count or sample['simulation_time_sec'] <= previous:
                            return False
                        previous = sample['simulation_time_sec']
                # Detect mutation while the initial scan was in progress too.
                checked_path(report['trace'])
                if len(self._verified_trace_sequences)>=3:
                    self._verified_trace_sequences.pop(next(iter(self._verified_trace_sequences)))
                self._verified_trace_sequences[key]=(step_count,previous)
            step_count,previous=self._verified_trace_sequences[key]
            if step_count != report['prediction_mj_step_calls'] or previous != report['simulation_time_sec']:
                return False
            # A report's own ok flag is not evidence. Re-run the untouched
            # source validator over its exact persisted response and request.
            gate = self.original_gate(report['response'], request)
            if plain(gate) != report.get('original_gate'):
                return False
            report['return_wall_sec'] = case.get('return_wall_sec')
            reports.append(report)
        return qualification_checks(reports)['qualified']

    def assert_sources_current(self):
        self._production_candidate_loader.assert_current(self.production_candidate_binding)
        for path, sha in self.source_hashes.items():
            checked_path(dict(path=path, sha256=sha))
        checked_path(self.model_ref)
        checked_path(self.parameter_ref)
        for name, sha in self.assets.items():
            checked_path(dict(path=str(self.scene/name), sha256=sha))

    def original_gate(self, response, payload):
        from alicia_flexible_grasp.vision.mujoco_digital_twin_client import validate_mujoco_gate_response
        request = payload if isinstance(payload, dict) else {}
        require_lift = (True if request.get('model_choice') != 'unknown_tabletop' else
                        self.params.get('/mujoco_digital_twin/unknown_lift_gate_enabled', True))
        return validate_mujoco_gate_response(response, self.engine._echo_plan_id(request),
            self.params['/mujoco_digital_twin/min_score'],
            expected_candidate_source=request.get('candidate_source'),
            expected_candidate_source_lineage=request.get('candidate_source_lineage'),
            require_lift_success=require_lift)

    def configuration(self):
        result = dict(kind='request_derived_A_dynamic_predictor', binding=self.binding,
            scene_manifest=self.manifest_ref, parameter_record=self.parameter_ref,
            qualification=self.qualification_ref, qualified_for_gate=self.qualified_for_gate,
            original_server_contract=self.server_contract, bare_backend_default_snapshot_age_sec=self.engine.MAX_SNAPSHOT_AGE_SEC,
            object_truth_passed=False, live_world_state_accepted=False, network_connections=0,
            qpos_writes='initialization and detached kinematic scratch data only',
            controller='original Noetic segment coefficients and ctrl-only source command',
            physical_fidelity='ideal A servo/material model; no hardware calibration',
            result_scope='prediction only; never world rollout or complete-task success')
        if getattr(self, 'production_candidate_binding', None) is not None:
            result.update(production_candidate_binding=deepcopy(self.production_candidate_binding),
                          production_candidate_import=self._production_candidate_loader.import_receipt())
        return result

    def _compiled_contract(self, model):
        np, mj, original = self.np, self.mj, self.source_model
        if (model.nq, model.nv, model.nu) != (15, 14, 8):
            raise ValueError('prediction model dimensions changed')
        for name in dir(original.opt):
            if name.startswith('_'):
                continue
            value = getattr(original.opt, name)
            if isinstance(value, (int, float, np.ndarray)) and not np.array_equal(value, getattr(model.opt, name)):
                raise ValueError('prediction changed A numerical option: '+name)
        target = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'diagnostic_target')
        target_geom = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, 'target_obb')
        fields = ('body_mass', 'body_inertia', 'body_pos', 'body_quat', 'body_ipos', 'body_iquat',
            'geom_type', 'geom_pos', 'geom_quat', 'geom_size', 'geom_friction', 'geom_solref',
            'geom_solimp', 'geom_contype', 'geom_conaffinity', 'jnt_range', 'jnt_axis', 'jnt_pos',
            'actuator_ctrlrange', 'actuator_forcerange', 'actuator_gainprm', 'actuator_biasprm',
            'eq_data', 'exclude_signature')
        for name in fields:
            before, after = getattr(original, name), getattr(model, name)
            if name.startswith('body_'):
                keep = np.arange(model.nbody) != target
            elif name.startswith('geom_'):
                keep = np.arange(model.ngeom) != target_geom
            else:
                keep = slice(None)
            if not np.array_equal(before[keep], after[keep]):
                raise ValueError('prediction changed a compiled A physical field: '+name)
        return list(fields)

    def evaluate(self, payload, *, now_sec, timeout_sec, output, cancel_requested=None,
                 diagnostic_lift_handoff=False, on_state=None, display_run_id=None,
                 diagnostic_contact_handoff=False):
        """Bounded real prediction, also usable before gate qualification.

        The caller must use a new directory on its already verified output
        backend. A report has no authority to declare the real task successful.
        """
        if type(diagnostic_lift_handoff) is not bool or (on_state is not None and not callable(on_state)):
            raise TypeError('diagnostic mode must be bool; on_state must be callable or None')
        if type(diagnostic_contact_handoff) is not bool or (diagnostic_contact_handoff and not diagnostic_lift_handoff):
            raise ValueError('contact diagnostic requires explicit ineligible diagnostic lift mode')
        began = time.monotonic()
        timings = MeasuredTimings()
        output = Path(output)
        with timings.measure('record_io'):
            output.mkdir()
        with timings.measure('serialization'):
            raw = json.dumps(payload, allow_nan=False).encode('utf-8')
            payload = json.loads(raw)
        with timings.measure('record_io'):
            (output/'request.json').write_bytes(raw)
        plan_id = self.engine._echo_plan_id(payload)
        timeout = float(timeout_sec)
        if not math.isfinite(timeout) or not 0. < timeout <= 120. or not math.isfinite(float(now_sec)):
            raise ValueError('prediction wall budget must be finite and at most 120 seconds')
        if not self.lock.acquire(blocking=False):
            raise PredictionStop('MUJOCO_PREDICTOR_BUSY', 'another isolated prediction owns the evaluator')
        report = dict(schema=1, kind='a_dynamic_twin_prediction', binding=self.binding,
            request=reference(output/'request.json'), scene_manifest=self.manifest_ref,
            now_sec=float(now_sec), timeout_sec=timeout, configuration=self.configuration(),
            diagnostic_lift_handoff=diagnostic_lift_handoff,
            diagnostic_contact_handoff=diagnostic_contact_handoff,
            controller_scope=('diagnostic_only_continuous_frozen_following_offset' if diagnostic_lift_handoff
                              else 'continuous_prediction_servo_reference_from_actual_ctrl_hold'),
            authenticated_mapped_execution=False,
            physical_model_truth_used=False, full_task_success=None, hardware_connected=False)
        rollout = None
        rows = []
        try:
            self.assert_sources_current()
            normalized = self.engine._validate_v3_payload(payload, now_sec=now_sec,
                max_snapshot_age_sec=self.backend.max_snapshot_age_sec)
            if (normalized['model_choice'] != 'unknown_tabletop'
                    or normalized['object_model']['mass_kg'] != self.params['/mujoco_digital_twin/unknown_object_mass_bound/maximum_mass_kg']
                    or normalized['object_model']['friction'] != self.params['/mujoco_digital_twin/object_model/friction_lower_bound']):
                raise PredictionStop('A_TWIN_OBJECT_DYNAMICS_POLICY_MISMATCH',
                    'only original unknown-object mass/friction policy is supported')
            rollout = _Rollout(self, normalized, output, began+timeout, cancel_requested,
                diagnostic_lift_handoff=diagnostic_lift_handoff, on_state=on_state, timings=timings,
                display_run_id=display_run_id,diagnostic_contact_handoff=diagnostic_contact_handoff)
            rows, response = rollout.run()
        except (self.engine.ProtocolValidationError, PredictionStop) as exc:
            response = self.backend._score_response(plan_id, rows, False, False, False,
                exc.code, str(exc), [str(exc)])
        except Exception as exc:
            response = self.backend._score_response(plan_id, rows, False, False, False,
                'A_TWIN_MODEL_OR_INTERFACE_INVALID', type(exc).__name__+': '+str(exc), [str(exc)])
        finally:
            if rollout:
                rollout.close()
            self.lock.release()
        request = payload if isinstance(payload, dict) else {}
        response['candidate_source'] = request.get('candidate_source')
        response['candidate_source_lineage'] = request.get('candidate_source_lineage')
        response['used_joint_state_source'] = 'request'
        summary = rollout.summary(response) if rollout else dict(prediction_mj_step_calls=0,
            qpos_written_during_dynamic_steps=False, final_state_sha256=None, stages_completed=[])
        response['a_prediction'] = dict(summary, model_source_sha256=self.model_ref['sha256'],
            object_truth_used=False, hardware_calibrated=False, full_task_success=None,
            diagnostic_lift_handoff=diagnostic_lift_handoff, authenticated_mapped_execution=False)
        require_lift = (True if request.get('model_choice') != 'unknown_tabletop' else
                        self.params.get('/mujoco_digital_twin/unknown_lift_gate_enabled', True))
        gate = self.original_gate(response, request)
        report.update(response=response, original_gate=plain(gate), require_lift_success=require_lift,
            first_failure=(dict(code=response['failure_code'],reason=response['failure_reason'],
                phase=getattr(rollout,'phase','request_validation')) if response.get('failure_code') else None),
            wall_sec=time.monotonic()-began, measured_timings=timings.report(self.np), **summary)
        report['run_id']=display_run_id or 'mujoco-'+__import__('uuid').uuid4().hex
        with timings.measure('serialization'):
            encoded = json.dumps(plain(report), ensure_ascii=False, allow_nan=False, indent=2)+'\n'
        with timings.measure('record_io'):
            with (output/'result.json').open('x') as stream:
                stream.write(encoded)
            if (output/'result.json').read_text() != encoded:
                raise OSError('prediction result readback differs')
            response['a_prediction']['report'] = reference(output/'result.json')
        # This separate append-only artifact can include result.json's own
        # serialization/write. Its own write and final hash are excluded.
        write_new(output/'performance.json', dict(timings.report(self.np),
            scope='evaluation through persisted result.json; excludes this performance artifact',
            evaluation_wall_sec=time.monotonic()-began))
        response['a_prediction']['performance'] = reference(output/'performance.json')
        return response


class _Rollout:
    """The only dynamic MjData owner; detached IK never mutates this state."""
    def __init__(self, owner, payload, output, deadline, cancel_requested=None, *,
                 diagnostic_lift_handoff=False, on_state=None, timings=None, display_run_id=None,
                 diagnostic_contact_handoff=False, stop_after_closure=False,
                 trajectory_horizon=False, constraint_diagnostics='all_steps'):
        self.owner, self.p, self.output, self.deadline = owner, payload, output, deadline
        self.cancel_requested = cancel_requested
        self.diagnostic_lift_handoff = diagnostic_lift_handoff
        self.diagnostic_contact_handoff=diagnostic_contact_handoff
        self.stop_after_closure=bool(stop_after_closure)
        self.trajectory_horizon=bool(trajectory_horizon)
        if self.trajectory_horizon and (not self.stop_after_closure or diagnostic_contact_handoff):
            raise ValueError('derived horizon requires the original pre-lift closure path')
        self.simulation_horizon=None
        if constraint_diagnostics not in ('all_steps','phase_and_terminal'):
            raise ValueError('unknown constraint diagnostic policy')
        if constraint_diagnostics!='all_steps' and not self.stop_after_closure:
            raise ValueError('reduced extra diagnostics require the independent closure phase')
        self.constraint_diagnostics_policy=constraint_diagnostics
        self.last_constraint_step=0
        self.last_constraint_phase=None
        self.on_state = on_state
        self.timings = timings if timings is not None else MeasuredTimings()
        self.reference_history = deque()
        self.np, self.mj, self.engine, self.backend = owner.np, owner.mj, owner.engine, owner.backend
        np, mj = self.np, self.mj
        self.steps, self.step_wall_ns, self.stages = 0, 0, []
        self.phase = 'initialization'
        self.trace = None
        self.constraint_trace = None
        self.constraint_rows = 0
        self.display=None
        self.last, self.ik_rows = None, []
        root = ET.fromstring(request_scene_xml(owner.source_xml, payload))
        root.find('compiler').set('meshdir', str(owner.scene/'assets'))
        path = output/'prediction_model.xml'
        if display_run_id:
            import shutil
            scene=output/'scene';(scene/'assets').mkdir(parents=True)
            for name,expected in owner.assets.items():
                shutil.copyfile(owner.scene/name,scene/name)
                if reference(scene/name)['sha256']!=expected:raise ValueError('display CAD copy changed')
            root.find('compiler').set('meshdir','assets');path=scene/'model.xml'
        path.write_text(ET.tostring(root, encoding='unicode'))
        self.model_ref = reference(path)
        self.m, compilation = owner.compiled_models.load(path, owner.assets)
        write_new(output/'model_compilation.json',compilation)
        fields = owner._compiled_contract(self.m)
        self.d = mj.MjData(self.m)
        def joint(name): return mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_JOINT, name)
        def body(name): return mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_BODY, name)
        self.joints = [joint(n) for n in owner.arm_names+('left_finger', 'right_finger')]
        self.actuators = [mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_ACTUATOR, n+'_act')
                          for n in owner.arm_names+('left_finger', 'right_finger')]
        self.qadr = self.m.jnt_qposadr[self.joints]
        self.dofs = self.m.jnt_dofadr[self.joints]
        self.palm, self.left, self.right = body('Link6'), body('Link7'), body('Link8')
        self.target, self.support = body('diagnostic_target'), body('detected_support')
        self.mimic_eq_id = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_EQUALITY, 'A_urdf_finger_mimic')
        self.object_joint = joint('diagnostic_target_free')
        if min(self.joints+self.actuators+[self.palm, self.left, self.right, self.target, self.support, self.object_joint]) < 0:
            raise ValueError('A body/joint/actuator mapping is incomplete')
        values = dict(zip(payload['joint_names'], payload['joint_positions']))
        if 'right_finger' not in values or not 0. <= values['right_finger'] <= .05:
            raise PredictionStop('JOINT_STATE_INVALID', 'public right_finger total aperture is required')
        gap = values['right_finger']
        self.targets = np.array([values[n] for n in owner.arm_names]+[-gap/2., gap/2.])
        if np.any(self.targets < self.m.actuator_ctrlrange[:, 0]) or np.any(self.targets > self.m.actuator_ctrlrange[:, 1]):
            raise PredictionStop('JOINT_STATE_INVALID', 'requested state exceeds unchanged A control range')
        # The sole writes to dynamic qpos: an explicit prediction initialization.
        self.d.qpos[self.qadr] = self.targets
        state = self.engine._dynamic_scene_state(payload)
        meta = dict(object_joint=self.object_joint, support_mocap_id=int(self.m.body_mocapid[self.support]))
        self.engine._apply_dynamic_scene_state(self.m, self.d, meta, state)
        self.backend._command_arm_joint_positions(self.m, self.d, self.joints, self.actuators, self.targets)
        mj.mj_forward(self.m, self.d)
        self.support_pos, self.support_quat = self.d.mocap_pos.copy(), self.d.mocap_quat.copy()
        actual = self.tool(self.d)
        expected = owner.fk(self.targets[:6])
        if (np.max(np.abs(actual[:3, :3]-expected[:3, :3])) > 5e-6
                or np.linalg.norm(actual[:3, 3]-expected[:3, 3]) > 2e-6):
            raise ValueError('A MuJoCo tool0 differs from paired production URDF')
        self.meshes = []
        for finger in (self.left, self.right):
            pieces = []
            for g in range(self.m.ngeom):
                if int(self.m.geom_bodyid[g]) != finger or not (self.m.geom_contype[g] or self.m.geom_conaffinity[g]):
                    continue
                if int(self.m.geom_type[g]) != int(mj.mjtGeom.mjGEOM_MESH):
                    raise ValueError('A original finger collision mesh is required')
                mesh = int(self.m.geom_dataid[g])
                start, count = int(self.m.mesh_vertadr[mesh]), int(self.m.mesh_vertnum[mesh])
                # MuJoCo stores compiled vertices as float32; projection axes
                # are float64. Convert the immutable source vertices once,
                # exactly as NumPy previously did on every matrix product.
                pieces.append((g, np.asarray(self.m.mesh_vert[start:start+count],dtype=np.float64).copy()))
            if not pieces:
                raise ValueError('A finger collision mesh is absent')
            self.meshes.append(pieces)
        self.body_names = tuple(mj.mj_id2name(self.m,mj.mjtObj.mjOBJ_BODY,i) or 'world'
                                for i in range(self.m.nbody))
        self.aperture_projection=None
        if getattr(owner,'aperture_projection','original')=='cached':
            from .cad_aperture import CadAperture
            self.aperture_projection=CadAperture(mj,np,self.m,self.palm,
                [self.left,self.right],self.meshes,self.d)
        # Keep every JSON sample losslessly. Uncompressed 250 MB predictions
        # triggered sustained-write stalls inside the original wall deadline.
        # Both streams close/flush on every normal or rejected rollout.
        from .prediction_records import open_prediction_trace
        self.trace_path=output/'steps.jsonl.gz'
        self.constraint_trace_path=output/'constraints.jsonl.gz'
        self.trace = open_prediction_trace(self.trace_path,'xt')
        self.constraint_trace = open_prediction_trace(self.constraint_trace_path,'xt')
        with self.timings.measure('constraint_metadata_record_io'):
            write_new(output/'constraint_model_snapshot.json', self.constraint_model_snapshot())
        write_new(output/'prediction_contract.json', dict(schema=1, model=self.model_ref,
            preserved_robot_compiled_fields=fields, original_physics_options_preserved=True,
            object_model_source='request.object_model only; exact dimensions without hidden truth',
            support_pose_source='request.support_plane only', target_initial_state=state,
            initial_robot_positions=self.targets.tolist(), initial_velocities_assumed_zero=True,
            missing_schema_fields=['joint velocities', 'object velocities'],
            local_tool_from_Link6=owner.local_tool.tolist(), maximum_gap_m=.05,
            jaw_axis_convention='from A left finger toward A right finger',
            normal_convention='physical contact normal force direction on predicted object',
            controller_hardware_calibrated=False, full_task_success=None,
            diagnostic_lift_handoff=diagnostic_lift_handoff,
            authenticated_mapped_execution=False, sdk_quantization_simulated=False,
            diagnostic_controller_assumption='continuous ctrl-only A servos; optional pure frozen following-offset lift',
            gate_qualification_eligible=not diagnostic_lift_handoff and not self.stop_after_closure,
            requested_physical_endpoint='loaded_opposed_closure' if self.stop_after_closure else 'lift',
            lift_physics_requested=not self.stop_after_closure))
        write_new(output/'aperture_projection.json',dict(
            requested=getattr(owner,'aperture_projection','original'),
            prismatic_cache=bool(self.aperture_projection and self.aperture_projection.cached),
            source=reference(Path(__file__).with_name('cad_aperture.py')),
            original_projection_fallback_near_gap_limits_m=1e-12,
            physical_state_or_checks_changed=False))
        if display_run_id:
            from .prediction_display import PredictionDisplay
            self.display=PredictionDisplay(self,display_run_id)

    def constraint_model_snapshot(self):
        """Read exact compiled constraint/mechanical fields; change nothing."""
        m, eq = self.m, self.mimic_eq_id
        def value(obj, name, index=None):
            item = getattr(obj, name, None)
            return None if item is None else plain(item if index is None else item[index])
        bodies = m.jnt_bodyid[self.joints]
        return dict(schema=1, prediction_only=True, model=self.model_ref,
            physical_parameters_modified=False, hardware_calibration_claimed=False,
            joint_names=list(self.owner.arm_names)+['left_finger', 'right_finger'],
            joint_ids=list(map(int, self.joints)), qpos_addresses=self.qadr.tolist(),
            dof_addresses=self.dofs.tolist(), body_ids=bodies.tolist(),
            joint_fields={name:value(m, name, self.joints) for name in
                ('jnt_type', 'jnt_axis', 'jnt_pos', 'jnt_range', 'jnt_stiffness', 'jnt_solref', 'jnt_solimp')},
            dof_fields={name:value(m, name, self.dofs) for name in
                ('dof_damping', 'dof_armature', 'dof_frictionloss', 'dof_solref', 'dof_solimp')},
            body_fields={name:value(m, name, bodies) for name in
                ('body_mass', 'body_inertia', 'body_pos', 'body_quat', 'body_ipos', 'body_iquat')},
            qpos0=value(m, 'qpos0', self.qadr),
            mimic_equality=dict(name='A_urdf_finger_mimic', id=int(eq),
                fields={name:value(m, name, eq) if eq >= 0 else None for name in
                    ('eq_type', 'eq_obj1id', 'eq_obj2id', 'eq_active0', 'eq_data', 'eq_solref', 'eq_solimp')},
                initial_data_active=value(self.d, 'eq_active', eq) if eq >= 0 else None),
            options={name:value(m.opt, name) for name in
                ('timestep', 'integrator', 'solver', 'jacobian', 'iterations', 'tolerance',
                 'ls_iterations', 'ls_tolerance', 'disableflags', 'enableflags')},
            unavailable_fields_are_null=True)

    def constraint_diagnostics(self):
        """Read the already-computed post-step/forward state, with no solve."""
        d, eq = self.d, self.mimic_eq_id
        def value(name, index=None):
            item = getattr(d, name, None)
            if item is None:
                return None
            item = item if index is None else item[index]
            # MuJoCo numeric arrays/scalars already convert exactly to JSON
            # numbers. Avoid recursively inspecting each scalar every step.
            return item.tolist() if hasattr(item, 'tolist') else plain(item)
        count = int(d.nefc)
        equality_type = int(self.mj.mjtConstraint.mjCNSTR_EQUALITY)
        selected = (self.np.flatnonzero((d.efc_type[:count] == equality_type)
                    & (d.efc_id[:count] == eq)).tolist() if eq >= 0 else [])
        fields = ('efc_id', 'efc_type', 'efc_pos', 'efc_margin', 'efc_vel', 'efc_aref',
                  'efc_force', 'efc_b', 'efc_D', 'efc_R', 'efc_state')
        return dict(step=self.steps, phase=self.phase, simulation_time_sec=float(d.time),
            sample_timing='after existing post-mj_step mj_forward; same state as steps.jsonl',
            additional_forward_or_step_calls=0, prediction_only=True,
            qpos=d.qpos[self.qadr].tolist(), qvel=d.qvel[self.dofs].tolist(),
            ctrl=d.ctrl[self.actuators].tolist(),
            joint_dof_fields={name:value(name, self.dofs) for name in
                ('qfrc_bias', 'qfrc_constraint', 'qfrc_actuator', 'qfrc_passive',
                 'qfrc_smooth', 'qacc', 'qacc_smooth')},
            force_units=['N*m']*6+['N']*2,
            mimic_qpos_sum_m=float(d.qpos[self.qadr[-2]]+d.qpos[self.qadr[-1]]),
            mimic_equality_id=int(eq), active=value('eq_active', eq) if eq >= 0 else None,
            nefc=count, equality_constraint_type=equality_type,
            equality_rows=[dict(row_index=index, **{name:value(name, index) for name in fields})
                           for index in selected],
            missing_efc_fields=[name for name in fields if not hasattr(d, name)],
            qacc_scope='existing post-step forward evaluation; not a finite-difference measurement')

    def record_constraint_diagnostics(self):
        with self.timings.measure('constraint_diagnostic_capture'):
            row = self.constraint_diagnostics()
        with self.timings.measure('constraint_diagnostic_serialization'):
            encoded = encode_trace_record(row)
        with self.timings.measure('constraint_diagnostic_record_io'):
            self.constraint_trace.write(encoded)
        self.constraint_rows += 1
        self.last_constraint_step=self.steps
        self.last_constraint_phase=self.phase

    def record_step_constraint_diagnostics(self):
        """Extra solver internals only; every physical state/check is retained."""
        if (getattr(self,'constraint_diagnostics_policy','all_steps')=='all_steps'
                or self.steps==1 or self.phase!=self.last_constraint_phase):
            self.record_constraint_diagnostics()

    def check_time(self):
        if self.cancel_requested is not None and self.cancel_requested():
            raise PredictionStop('MUJOCO_PREDICTION_CANCELLED', 'isolated task shutdown cancelled this prediction')
        if time.monotonic() >= self.deadline:
            raise PredictionStop('MUJOCO_PREDICTION_TIMEOUT', 'frozen prediction wall budget exhausted')
        if getattr(self,'trajectory_horizon',False):
            if self.simulation_horizon is not None and self.steps > self.simulation_horizon['total_steps']:
                raise PredictionStop('MUJOCO_PREDICTION_BUDGET', 'derived closure step budget exceeded')
        elif float(self.d.time) > 120.:
            raise PredictionStop('MUJOCO_PREDICTION_BUDGET', '120 second prediction simulation bound exceeded')

    def tool(self, data):
        matrix = self.np.eye(4)
        matrix[:3, :3] = data.xmat[self.palm].reshape(3, 3)
        matrix[:3, 3] = data.xpos[self.palm]
        return matrix @ self.owner.local_tool

    def solve(self, seed, pose, name):
        """Source damped IK with exact tool0 point/Jacobian in scratch MjData."""
        self.phase = 'ik:'+name
        np, mj, m = self.np, self.mj, self.m
        scratch = self.backend._copy_data(m, seed, kinematics_only=True)
        target = np.array(pose['position_m'])
        rotation = self.engine._quat_xyzw_to_matrix(pose['quaternion_xyzw'])
        strict = self.p['model_choice'] == 'unknown_tabletop'
        ptol = self.engine.CARTESIAN_LIFT_POSITION_TOLERANCE_M if strict else .005
        rtol = self.engine.CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD if strict else .16
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for iteration in range(1, (400 if strict else 240)+1):
            self.check_time()
            self.backend._forward_kinematics(m, scratch)
            tool = self.tool(scratch)
            pe, re = target-tool[:3, 3], self.engine._orientation_error(tool[:3, :3], rotation)
            if np.linalg.norm(pe) <= ptol and np.linalg.norm(re) <= rtol:
                break
            mj.mj_jac(m, scratch, jp, jr, tool[:3, 3], self.palm)
            jac = np.vstack((jp[:, self.dofs[:6]], .25*jr[:, self.dofs[:6]]))
            err = np.concatenate((pe, .25*re))
            lhs, rhs = jac.T@jac+.025*np.eye(6), jac.T@err
            try:
                delta = np.linalg.solve(lhs, rhs)
            except np.linalg.LinAlgError:
                delta = np.linalg.lstsq(lhs, rhs, rcond=None)[0]
            q = scratch.qpos[self.qadr[:6]]+.45*np.clip(delta, -.08, .08)
            scratch.qpos[self.qadr[:6]] = np.clip(q, m.jnt_range[self.joints[:6], 0], m.jnt_range[self.joints[:6], 1])
        self.backend._forward_kinematics(m, scratch)
        tool = self.tool(scratch)
        perr = float(np.linalg.norm(target-tool[:3, 3]))
        rerr = float(np.linalg.norm(self.engine._orientation_error(tool[:3, :3], rotation)))
        row = dict(success=perr <= ptol and rerr <= rtol,
            joint_positions=scratch.qpos[self.qadr[:6]].tolist(), position_error_m=perr,
            orientation_error=rerr, iterations=iteration)
        return row, scratch

    def measure(self):
        np, mj, m, d = self.np, self.mj, self.m, self.d
        source_axis = d.xmat[self.palm].reshape(3, 3)[:, 1]
        # Project each local vertex directly onto the transformed axis. This
        # is the same support function, without constructing every world xyz.
        cache=getattr(self,'aperture_projection',None)
        gap=cache.measure(d) if cache is not None else None
        if (cache is None or not cache.cached
                or min(abs(gap),abs(gap-.05),abs(gap-(.05+1e-9)))<1e-12):
            bounds = []
            for pieces in self.meshes:
                part = []
                for g,v in pieces:
                    projection=v@(d.geom_xmat[g].reshape(3,3).T@source_axis)
                    offset=float(d.geom_xpos[g]@source_axis)
                    part.append((float(projection.min()+offset),float(projection.max()+offset)))
                bounds.append(part)
            gap = min(lo for lo,_ in bounds[0])-max(hi for _,hi in bounds[1])
        if abs(gap-(.05+1e-9)) < 1e-12:
            # Retain the exact old floating-point decision at the hard gate.
            projected = [np.concatenate([(v@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g])@source_axis
                                        for g,v in pieces]) for pieces in self.meshes]
            gap = float(projected[0].min()-projected[1].max())
        axis = -source_axis
        contacts, bodies, finger_contacts = [], [], []
        forces = {'left': 0., 'right': 0.}
        support_force = 0.
        force = np.empty(6)
        for i in range(d.ncon):
            contact = d.contact[i]
            b1, b2 = int(m.geom_bodyid[contact.geom1]), int(m.geom_bodyid[contact.geom2])
            n1, n2 = self.body_names[b1], self.body_names[b2]
            bodies.append(self.engine.BodyContact(n1, n2, float(contact.dist)))
            mj.mj_contactForce(m, d, i, force)
            pair = {b1, b2}
            contacts.append(dict(body1=n1, body2=n2, distance_m=float(contact.dist),
                position_base_m=contact.pos.tolist(), normal_force_n=float(force[0])))
            if pair == {self.target, self.support}:
                support_force += max(0., float(force[0]))
            for finger, body in (('left', self.left), ('right', self.right)):
                if pair != {self.target, body}:
                    continue
                normal = contact.frame[:3].copy()*(1. if b2 == self.target else -1.)
                force_n = max(0., float(force[0]))
                forces[finger] += force_n
                finger_contacts.append(dict(finger=finger, position_base_m=contact.pos.tolist(),
                    normal_base=normal.tolist(), normal_force_n=force_n, distance_m=float(contact.dist),
                    abs_normal_jaw_axis_cos=abs(float(normal@axis))))
        classification = self.engine._classify_close_contacts(bodies, 'Link7', 'Link8', object_body='diagnostic_target')
        # This original helper also normalizes the recorded jaw axis in place;
        # retain that numerical side effect even for a one-sided/no-contact state.
        opposed = self.engine._has_opposed_finger_contact_pair(finger_contacts, d.xpos[self.target], axis)
        # The hash-bound source dataclass contains only bools and a tuple of
        # strings. Copy its fields without a recursive deepcopy every step.
        # Both original contact classifiers above still execute unchanged.
        classification = vars(classification).copy()
        classification['two_sided'] = bool(classification['two_sided'] and opposed)
        grip = dict(measured_inner_gap_m=gap, jaw_axis_base=axis.tolist(),
            left_object_normal_force_n=forces['left'], right_object_normal_force_n=forces['right'],
            finger_object_contacts=finger_contacts,
            left_finger_qpos_m=float(d.qpos[self.qadr[-2]]), right_finger_qpos_m=float(d.qpos[self.qadr[-1]]),
            left_ctrl_target_m=float(d.ctrl[self.actuators[-2]]), right_ctrl_target_m=float(d.ctrl[self.actuators[-1]]),
            left_actuator_force_n=float(d.actuator_force[self.actuators[-2]]),
            right_actuator_force_n=float(d.actuator_force[self.actuators[-1]]))
        return dict(simulation_time_sec=float(d.time), qpos=d.qpos.tolist(), qvel=d.qvel.tolist(),
            ctrl=d.ctrl.tolist(), actuator_force=d.actuator_force.tolist(), contacts=contacts,
            object_position_m=d.xpos[self.target].tolist(), tool_pose=self.tool(d).tolist(),
            support_normal_force_n=support_force, gripper=grip, classification=classification)

    def advance(self, targets, phase, *, allow_finger=False):
        np, m, d = self.np, self.m, self.d
        self.phase = phase
        self.check_time()
        if getattr(self,'trajectory_horizon',False) and (self.simulation_horizon is None
                or self.steps >= self.simulation_horizon['total_steps']):
            raise PredictionStop('MUJOCO_PREDICTION_BUDGET', 'no remaining derived closure steps')
        if not hasattr(self, 'timings'):
            self.timings = MeasuredTimings()
        with self.timings.measure('controller'):
            before_q, before_v, before_time = d.qpos.copy(), d.qvel.copy(), float(d.time)
            previous_ctrl = d.ctrl.copy()
            self.backend._command_arm_joint_positions(m, d, self.joints, self.actuators, targets)
            if not (before_q == d.qpos).all() or not (before_v == d.qvel).all():
                raise PredictionStop('A_TWIN_CONTROLLER_REWROTE_STATE', 'ctrl transport rewrote dynamic qpos/qvel')
            if (not np.isfinite(d.ctrl).all() or (d.ctrl < m.actuator_ctrlrange[:, 0]).any()
                    or (d.ctrl > m.actuator_ctrlrange[:, 1]).any()):
                def numbers(values):
                    return [float(x) if np.isfinite(x) else str(float(x)) for x in values]
                with self.timings.measure('record_io'):
                    write_new(self.output/'control_rejection.json',dict(schema=1,phase=phase,
                        before_step=self.steps+1,simulation_time_sec=before_time,
                        actuator_ids=list(map(int,self.actuators)),requested_targets=numbers(targets),
                        previous_ctrl=numbers(previous_ctrl),written_ctrl=numbers(d.ctrl),
                        control_bounds=m.actuator_ctrlrange.tolist(),
                        lower_excess=numbers(np.minimum(d.ctrl-m.actuator_ctrlrange[:,0],0.)),
                        upper_excess=numbers(np.maximum(d.ctrl-m.actuator_ctrlrange[:,1],0.)),
                        rejected_before_mj_step=True,control_limits_relaxed=False))
                raise PredictionStop('A_TWIN_CONTROL_LIMIT', 'A control target exceeds unchanged range')
            delta = d.ctrl[self.actuators]-previous_ctrl[self.actuators]
        tick = time.perf_counter_ns()
        self.mj.mj_step(m, d)
        cost = time.perf_counter_ns()-tick
        self.timings.add('mj_step', cost)
        self.steps += 1
        self.step_wall_ns += cost
        with self.timings.measure('mj_forward'):
            self.mj.mj_forward(m, d)
        if (self.backend._numerical_instability_events(d) or not np.isfinite(d.qpos).all()
                or not np.isfinite(d.qvel).all() or float(d.time) <= before_time):
            np.savez(self.output/'invalid_dynamic_state.npz',qpos=d.qpos,qvel=d.qvel,qacc=d.qacc,ctrl=d.ctrl)
            raise PredictionStop('MUJOCO_NUMERICAL_INSTABILITY', 'prediction dynamics became invalid or reset')
        self.record_step_constraint_diagnostics()
        with self.timings.measure('state_measurement'):
            self.last = self.measure()
        with self.timings.measure('serialization'):
            encoded = encode_trace_record(dict(self.last, step=self.steps, phase=phase,
                mj_step_wall_ns=cost, ctrl_delta=delta.tolist(),
                max_arm_ctrl_delta_rad=float(np.max(np.abs(delta[:6])))))
        with self.timings.measure('record_io'):
            self.trace.write(encoded)
        # A bounded window of genuine prediction states, not world feedback.
        stamp = int(round(float(d.time)*1e9))
        self.reference_history.append(dict(step=self.steps, simulation_time_ns=stamp,
            qpos=d.qpos[self.qadr].copy(), ctrl=d.ctrl[self.actuators].copy()))
        while len(self.reference_history)>1 and self.reference_history[1]['simulation_time_ns'] < stamp-500_000_000:
            self.reference_history.popleft()
        q = d.qpos[self.qadr]
        failure = None
        if cost > 2_000_000_000:
            failure = 'A_TWIN_STEP_WATCHDOG'
        elif self.last['gripper']['measured_inner_gap_m'] > .05+1e-9:
            failure = 'A_TWIN_PHYSICAL_APERTURE_LIMIT'
        elif (q < m.jnt_range[self.joints, 0]-1e-9).any() or (q > m.jnt_range[self.joints, 1]+1e-9).any():
            failure = 'A_TWIN_PHYSICAL_JOINT_LIMIT'
        elif (d.actuator_force < m.actuator_forcerange[:, 0]-1e-9).any() or (d.actuator_force > m.actuator_forcerange[:, 1]+1e-9).any():
            failure = 'A_TWIN_ACTUATOR_FORCE_LIMIT'
        elif (not (self.support_pos == d.mocap_pos).all() or not (self.support_quat == d.mocap_quat).all()
                or d.xfrc_applied.any() or d.qfrc_applied.any()):
            failure = 'A_TWIN_FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'
        elif abs(float(q[-2]+q[-1])) > .0005:
            failure = 'A_TWIN_FINGER_MIMIC_RESIDUAL'
        if failure:
            raise PredictionStop(failure, 'unchanged physical contract failed during '+phase)
        classification = self.last['classification']
        if classification['disallowed_collision']:
            raise PredictionStop('MUJOCO_COLLISION', 'disallowed contact during '+phase+': '+str(classification['disallowed_contacts']))
        for contact in self.last['contacts']:
            pair = {contact['body1'], contact['body2']}
            if 'diagnostic_target' not in pair and 'detected_support' not in pair and len(pair) > 1:
                raise PredictionStop('MUJOCO_COLLISION', 'robot self collision during '+phase+': '+str(pair))
        if not allow_finger and (classification['left_contact'] or classification['right_contact']):
            raise PredictionStop('MUJOCO_CONTACT_FAILED', 'finger/object contact before closing during '+phase)
        self.targets = np.asarray(targets, float).copy()
        if getattr(self,'display',None) is not None:
            with self.timings.measure('display_observer'):
                self.display.update()
        self.emit_state(encoded)
        return self.last

    def emit_state(self, encoded):
        """Optional detached observation after a checked, recorded real step."""
        if self.on_state is not None:
            # Only a detached JSON value leaves this owner, never MjData or
            # a model handle. A slow observer uses the same original budget.
            with self.timings.measure('serialization'):
                snapshot = json.loads(encoded)
            snapshot.update(prediction_only=True, hardware_connected=False,
                full_task_success=None, diagnostic_lift_handoff=self.diagnostic_lift_handoff)
            with self.timings.measure('on_state_callback'):
                try:
                    self.on_state(snapshot)
                except Exception as exc:
                    raise PredictionStop('A_TWIN_STATE_OBSERVER_FAILED', type(exc).__name__+': '+str(exc)) from exc
            self.check_time()

    def segment(self, final, seconds, phase, allow_finger=False):
        from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial
        count = int(math.ceil(seconds/self.m.opt.timestep))
        exceeds = (self.simulation_horizon is None or self.steps+count > self.simulation_horizon['total_steps']
                   if getattr(self,'trajectory_horizon',False)
                   else count*self.m.opt.timestep+float(self.d.time) > 120.)
        if count < 1 or exceeds:
            raise PredictionStop('MUJOCO_PREDICTION_BUDGET', 'trajectory exceeds the finite prediction horizon')
        a = SimpleNamespace(positions=self.targets, velocities=[0.]*8, accelerations=[0.]*8)
        b = SimpleNamespace(positions=final, velocities=[0.]*8, accelerations=[0.]*8)
        coefficients = segment_coefficients(a, b, count*self.m.opt.timestep, 8)
        for i in range(1, count+1):
            # Match SourceSpline.sample: the terminal sample is the exact
            # requested endpoint. Do not evaluate a cancelling polynomial
            # there, or clip any intermediate command to hide a violation.
            target = self.np.asarray(final,float).copy() if i == count else _polynomial(coefficients, i/count)
            self.advance(target, phase, allow_finger=allow_finger)
        self.stages.append(phase)

    def score(self, *, collision=False, contact=False, lift=False, code='', reason=''):
        return self.backend._score_response(self.p['plan_id'], self.ik_rows, collision, contact, lift,
            code, reason, [reason] if reason else ['all evaluated A prediction components passed'])

    def check_reference_path(self, waypoints):
        """Retain the original four by twenty interpolation collision gate.

        These are kinematic samples in a detached MjData, never physical
        progress. Their qpos writes cannot touch the dynamic rollout owner.
        The original object/support predicate is adapted only to A's name;
        additional robot self contacts still reject conservatively.
        """
        np = self.np
        scratch = self.backend._copy_data(self.m, self.d)
        scratch.qpos[self.qadr[-2:]] = [-.025, .025]
        previous = self.d.qpos[self.qadr[:6]].copy()
        checks = []
        try:
            if len(waypoints) != 4:
                raise PredictionStop('PLAN_INVALID', 'four source reference segments are required')
            for name, target in zip(self.engine.TRAJECTORY_NAMES, waypoints):
                self.phase = 'reference_collision:'+name
                target = np.asarray(target, float)
                for alpha in np.linspace(0., 1., 20):
                    self.check_time()
                    scratch.qpos[self.qadr[:6]] = (1.-alpha)*previous+alpha*target
                    self.mj.mj_forward(self.m, scratch)
                    contacts = self.backend._body_contacts(self.m, scratch)
                    classification = self.engine._classify_close_contacts(contacts, 'Link7', 'Link8',
                        object_body='diagnostic_target')
                    forbidden_finger = (name not in ('grasp', 'lift') and
                        (classification.left_contact or classification.right_contact))
                    self_collision = any(c.first_body != c.second_body and
                        'diagnostic_target' not in (c.first_body, c.second_body) and
                        'detected_support' not in (c.first_body, c.second_body) for c in contacts)
                    rejected = bool(classification.disallowed_collision or forbidden_finger or self_collision)
                    checks.append(dict(stage=name, alpha=float(alpha), joint_positions=scratch.qpos[self.qadr[:6]].tolist(),
                        contact_pairs=[dict(body1=c.first_body, body2=c.second_body, distance_m=c.distance_m) for c in contacts],
                        rejected=rejected))
                    if rejected:
                        raise PredictionStop('MUJOCO_COLLISION', 'original sampled reference collision gate rejected '+name)
                previous = target
        finally:
            write_new(self.output/'kinematic_path_checks.json', dict(schema=1,
                source_method='MujocoDigitalTwinBackend._check_trajectory_collisions',
                original_segments=4, original_samples_per_segment=20, checks=checks,
                real_mj_step_calls=0, dynamic_state_used_for_kinematic_writes=False,
                acceptance_requires_separate_actual_rollout=True))
        self.stages.append('original_sampled_reference_collision_check')

    def prepare_closure_horizon(self, waypoints):
        """Plan exact ctrl endpoints/times in scratch, before any physical step."""
        from .closure_horizon import derive
        from .prediction_timing import retime_prediction_segment
        steps = int(math.floor(self.p['gripper']['close_settle_sec']/self.m.opt.timestep))
        if not 1 <= steps <= self.engine.MAX_DYNAMIC_LIFT_SAMPLES:
            raise PredictionStop('MUJOCO_CONTACT_FAILED', 'request closure sample budget is outside the source finite bound')
        previous = self.targets.copy()
        previous[-2:] = [-.025, .025]
        prepared = []
        for name, q in zip(self.engine.TRAJECTORY_NAMES[:3], waypoints[:3]):
            final = previous.copy(); final[:6] = q
            original = max(self.m.opt.timestep, 1.875*float(self.np.max(self.np.abs(q-previous[:6])))
                           /self.engine.DEFAULT_MAX_LIFT_JOINT_SPEED_RAD_S)
            with self.timings.measure('source_prediction_retiming'):
                duration, audit, limits = retime_prediction_segment(previous[:6], q, original, self.owner.params)
            prepared.append((final, duration, dict(schema=1, original_duration_sec=original,
                retimed_duration_sec=duration, source_controller_audit=audit,
                velocity_limits_rad_s=limits, source_geometry_unchanged=True, physical_parameter_changes={})))
            previous = final
        self.simulation_horizon = derive(float(self.m.opt.timestep),
            [float(self.owner.params['/gripper/open_wait_sec'])]+[item[1] for item in prepared], steps)
        write_new(self.output/'simulation_horizon.json', self.simulation_horizon)
        return prepared

    def run(self):
        np, e = self.np, self.engine
        try:
            scratch = self.backend._copy_data(self.m, self.d, kinematics_only=True)
            waypoints = []
            for name, pose in zip(e.TRAJECTORY_NAMES, self.p['trajectory']):
                row, scratch = self.solve(scratch, pose, name)
                self.ik_rows.append((name, row))
                if not row['success']:
                    raise PredictionStop('MUJOCO_IK_FAILED', 'A exact tool0 IK failed at '+name)
                waypoints.append(np.asarray(row['joint_positions']))
            self.check_reference_path(waypoints)
            prepared = self.prepare_closure_horizon(waypoints) if self.trajectory_horizon else None
            opened = self.targets.copy()
            opened[-2:] = [-.025, .025]
            self.segment(opened, float(self.owner.params['/gripper/open_wait_sec']), 'opening')
            for name, q in zip(e.TRAJECTORY_NAMES[:3], waypoints[:3]):
                if self.diagnostic_contact_handoff and name in ('approach','grasp'):
                    index=e.TRAJECTORY_NAMES.index(name)
                    self.contact_reference_diagnostic(name,self.p['trajectory'][index],q)
                    continue
                final = self.targets.copy()
                final[:6] = q
                # Analytic maximum speed of the source zero-endpoint quintic.
                duration = max(self.m.opt.timestep, 1.875*float(np.max(np.abs(q-self.targets[:6])))/e.DEFAULT_MAX_LIFT_JOINT_SPEED_RAD_S)
                if prepared is not None:
                    final, duration, timing = prepared[e.TRAJECTORY_NAMES.index(name)]
                else:
                    from .prediction_timing import retime_prediction_segment
                    original_duration = duration
                    with self.timings.measure('source_prediction_retiming'):
                        duration, audit, limits = retime_prediction_segment(self.targets[:6], q,
                            duration, self.owner.params)
                    timing=dict(schema=1, original_duration_sec=original_duration,
                        retimed_duration_sec=duration, source_controller_audit=audit,
                        velocity_limits_rad_s=limits, source_geometry_unchanged=True, physical_parameter_changes={})
                write_new(self.output/(name+'_source_timing.json'),timing)
                self.segment(final, duration, name)
            steps = int(math.floor(self.p['gripper']['close_settle_sec']/self.m.opt.timestep))
            if not 1 <= steps <= e.MAX_DYNAMIC_LIFT_SAMPLES:
                raise PredictionStop('MUJOCO_CONTACT_FAILED', 'request closure sample budget is outside the source finite bound')
            close_evidence = dict(requested_phase_samples=steps, preparation_samples=0, close_samples=0)
            for i in range(steps):
                self.advance(self.targets, 'support_preparation')
                close_evidence['preparation_samples'] = i+1
            if self.last['support_normal_force_n'] <= 0.:
                raise PredictionStop('MUJOCO_CONTACT_FAILED', 'predicted object lacks load-bearing support before closing')
            baseline = np.asarray(self.last['object_position_m'])
            final = self.targets.copy()
            gap = self.p['gripper']['close_target_inner_gap_m']
            final[-2:] = [-gap/2., gap/2.]
            from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial
            a = SimpleNamespace(positions=self.targets, velocities=[0.]*8, accelerations=[0.]*8)
            b = SimpleNamespace(positions=final, velocities=[0.]*8, accelerations=[0.]*8)
            coefficients = segment_coefficients(a, b, steps*self.m.opt.timestep, 8)
            maximum_displacement = 0.
            for i in range(1, steps+1):
                target = final.copy() if i == steps else _polynomial(coefficients, i/steps)
                state = self.advance(target, 'closing', allow_finger=True)
                close_evidence['close_samples'] = i
                displacement = float(np.linalg.norm(np.asarray(state['object_position_m'])-baseline))
                maximum_displacement = max(maximum_displacement, displacement)
                c = state['classification']
                if c['left_contact'] != c['right_contact'] and displacement > e.MAX_SINGLE_FINGER_OBJECT_MOTION_M:
                    raise PredictionStop('MUJOCO_CONTACT_FAILED', 'single-finger object displacement exceeded unchanged 2mm bound')
            close_evidence.update(max_object_displacement_from_preclose_m=maximum_displacement,
                close_final_state=self.last)
            self.close_evidence = close_evidence
            grip = self.last['gripper']
            if (not self.last['classification']['two_sided'] or min(grip['left_object_normal_force_n'], grip['right_object_normal_force_n']) <= 0.):
                raise PredictionStop('MUJOCO_CONTACT_FAILED', 'closing ended without loaded opposed finger contacts')
            self.stages.append('loaded_opposed_closure')
            if self.stop_after_closure:
                from .closure_only_diagnostic import closure_response
                response = closure_response(self.last, self.stages)
            else:
                response = self.lift(grip, steps)
            response['close_evidence'] = close_evidence
            return self.ik_rows, response
        except PredictionStop as exc:
            response = self.score(code=exc.code, reason=exc.reason)
            if hasattr(self, 'close_evidence'):
                response['close_evidence'] = self.close_evidence
            return self.ik_rows, response

    def contact_reference_diagnostic(self, name, goal, end_q, *, on_prepared=None):
        """Original pure whole-curve compensation on actual prediction samples.

        This component has no SDK/lease authority and remains ineligible for
        task qualification. No world object pose enters its path planner.
        """
        np,e=self.np,self.engine;dt=float(self.m.opt.timestep)
        from .prediction_feedback import wait_stationary_prediction
        sample=wait_stationary_prediction(self,name,
            prediction_source_clock=getattr(self.owner,'detached_stationary_sampler_clock',False))
        start_tool=self.tool(self.d);end=np.asarray(goal['position_m'])
        rotation=e._quat_xyzw_to_matrix(goal['quaternion_xyzw'])
        count=e._joint_limited_lift_sample_count(float(np.linalg.norm(end-start_tool[:3,3])),
            self.backend.lift_speed_m_s,dt,self.d.qpos[self.qadr[:6]],end_q,
            self.backend.max_lift_joint_speed_rad_s)
        scratch=self.backend._copy_data(self.m,self.d,kinematics_only=True)
        alphas=np.linspace(0.,1.,count);positions=[scratch.qpos[self.qadr[:6]].copy()]
        audit=dict(schema=1,diagnostic_only=True,gate_qualification_eligible=False,
            stage=name,stable_capture=sample,goal=deepcopy(goal),world_truth_used=False,
            dynamic_state_prescribed=False,first_step=None)
        try:
            for alpha in alphas[1:]:
                rot=e._slerp_rotation_matrix(start_tool[:3,:3],rotation,float(alpha));quat=np.empty(4)
                self.mj.mju_mat2Quat(quat,rot.reshape(-1))
                pose=dict(position_m=((1-alpha)*start_tool[:3,3]+alpha*end).tolist(),
                    quaternion_xyzw=[float(quat[1]),float(quat[2]),float(quat[3]),float(quat[0])])
                row,scratch=self.solve(scratch,pose,name+'_cartesian_waypoint')
                if not row['success']:raise PredictionStop('MUJOCO_IK_FAILED',name+' Cartesian IK failed')
                positions.append(np.asarray(row['joint_positions']))
            from .prediction_timing import retime_prediction_reference
            from .trajectory_component import wire
            with self.timings.measure('source_contact_reference_retiming'):
                alphas,positions,timing=retime_prediction_reference(alphas,positions,dt,self.owner.params)
            nominal,shifted,derivation=compensated_prediction_curve(positions,dt,self.owner.fk,sample,goal)
            commands=np.asarray([p.positions for p in shifted.joint_trajectory.points])
            for kind,curve in [('nominal',nominal),('command',shifted)]:
                path=self.output/(name+'_'+kind+'.bin');path.write_bytes(wire(curve));audit[kind]=reference(path)
            audit.update(source_controller_timing=timing,source_derivation=derivation)
            delta=np.diff(np.vstack((self.targets[:6],commands)),axis=0)
            if np.any(np.max(np.abs(delta),axis=0)/dt>np.asarray(timing['velocity_limits_rad_s'])+1e-9):
                raise PredictionStop('MUJOCO_LIFT_JOINT_SPEED_CONTRACT',name+' mapped reference speed rejected')
            self.check_lift_reference_paths(alphas,positions,commands,start_tool,end,rotation,
                stage=name,evidence=audit,allow_finger=False)
            if on_prepared is not None:
                on_prepared(commands, audit)
            for q in commands:
                target=self.targets.copy();target[:6]=q
                self.advance(target,name)
                if audit['first_step'] is None:audit['first_step']=self.steps
            audit.update(completed=True,actual_end_tool=self.tool(self.d).tolist(),
                final_position_error_m=float(np.linalg.norm(self.tool(self.d)[:3,3]-end)))
            self.stages.append(name)
        except BaseException as exc:
            audit.update(completed=False,error=dict(type=type(exc).__name__,message=str(exc)));raise
        finally:write_new(self.output/(name+'_contact_reference.json'),audit)

    def capture_stable_prediction_reference(self, *, phase='lift_reference_capture'):
        """Run the original stationary guard over actual prediction samples.

        The required positive epoch is local simulation time plus 1 ns. It
        never replaces the payload stamp/reception time and never represents
        a driver epoch, SDK packet, live task or accepted hardware feedback.
        """
        from alicia_flexible_grasp.robot.stationary_following import stationary_following_error
        self.phase = phase
        rows = tuple(self.reference_history)
        if not rows:
            raise PredictionStop('A_TWIN_STATIONARY_REFERENCE_MISSING', 'prediction has no actual state window')
        def message(row, frame, values, names):
            stamp = row['simulation_time_ns']+1
            return SimpleNamespace(header=SimpleNamespace(frame_id=frame,
                stamp=SimpleNamespace(to_nsec=lambda stamp=stamp:stamp)),
                name=list(names), position=list(values))
        sdk = [message(row, 'sdk_transmitted', row['ctrl'][:6], self.owner.arm_names) for row in rows]
        accepted = [message(row, 'sdk_measured',
            list(row['qpos'][:6])+[float(row['qpos'][7]-row['qpos'][6])],
            self.owner.arm_names+('right_finger',)) for row in rows]
        try:
            sample = stationary_following_error(self.owner.fk, sdk, accepted,
                now_sec=(rows[-1]['simulation_time_ns']+1)*1e-9, epoch_ns=1)
        except ValueError as exc:
            raise PredictionStop('A_TWIN_STATIONARY_REFERENCE_REJECTED', str(exc)) from exc
        if (not self.np.array_equal(sample['sdk_positions_rad'], self.d.ctrl[self.actuators[:6]])
                or not self.np.array_equal(sample['accepted_positions_rad'], self.d.qpos[self.qadr[:6]])):
            raise PredictionStop('A_TWIN_REFERENCE_CAPTURE_CHANGED', 'prediction state changed after its recorded sample')
        sample['prediction_only'] = True
        sample['source_scope'] = 'pure stationary test over continuous prediction ctrl and actual mj_step qpos'
        sample['authenticated_sdk_or_driver_epoch'] = False
        sample['source_step'] = rows[-1]['step']
        sample['local_clock'] = 'round(actual prediction simulation seconds * 1e9) + 1 ns; epoch 1 ns'
        return sample

    def check_lift_reference_paths(self, alphas, nominal, commands, start_tool, end, end_rotation,
                                   *,stage='lift',evidence=None,allow_finger=True):
        """Check both sampled curves in detached prediction geometry.

        The target stays at its predicted close state in these prechecks.
        Actual carried/contact behavior is checked only by the later mj_step
        rollout. This is not the production dual-occupancy motion proof.
        """
        np, e = self.np, self.engine
        if evidence is None:evidence=self.lift_reference_evidence
        scratch = self.backend._copy_data(self.m, self.d)
        dynamic_before = [self.d.qpos.copy(), self.d.qvel.copy(), self.d.ctrl.copy()]
        count, failure = 0, None
        path = self.output/(stage+'_path_checks.jsonl')
        with path.open('x', buffering=1) as stream:
            try:
                for domain, curve in (('nominal', nominal), ('raw_command', commands)):
                    for index, (alpha, q) in enumerate(zip(alphas, curve)):
                        self.phase = stage+'_reference_check:'+domain
                        self.check_time()
                        q = np.asarray(q, float)
                        if (q.shape != (6,) or not np.isfinite(q).all()
                                or np.any(q < self.m.jnt_range[self.joints[:6], 0])
                                or np.any(q > self.m.jnt_range[self.joints[:6], 1])
                                or np.any(q < self.m.actuator_ctrlrange[self.actuators[:6], 0])
                                or np.any(q > self.m.actuator_ctrlrange[self.actuators[:6], 1])):
                            failure = dict(domain=domain, index=index, alpha=float(alpha),
                                joint_positions_rad=q.tolist(), code='A_TWIN_CONTROL_LIMIT')
                            raise PredictionStop('A_TWIN_CONTROL_LIMIT', domain+' lift reference exceeds unchanged joint/control bounds')
                        scratch.qpos[self.qadr[:6]] = q
                        self.mj.mj_forward(self.m, scratch)
                        matrix = self.tool(scratch)
                        expected = (1.-alpha)*start_tool[:3, 3]+alpha*end
                        rotation = e._slerp_rotation_matrix(start_tool[:3, :3], end_rotation, float(alpha))
                        position_error = float(np.linalg.norm(matrix[:3, 3]-expected))
                        orientation_error = float(np.linalg.norm(e._orientation_error(matrix[:3, :3], rotation)))
                        contacts = self.backend._body_contacts(self.m, scratch)
                        classification = e._classify_close_contacts(contacts, 'Link7', 'Link8',
                            object_body='diagnostic_target')
                        self_collision = any(c.first_body != c.second_body and
                            'diagnostic_target' not in (c.first_body, c.second_body) and
                            'detected_support' not in (c.first_body, c.second_body) for c in contacts)
                        collision = bool(classification.disallowed_collision or self_collision or
                            (not allow_finger and (classification.left_contact or classification.right_contact)))
                        cartesian_invalid = domain == 'nominal' and (
                            position_error > e.CARTESIAN_LIFT_POSITION_TOLERANCE_M
                            or orientation_error > e.CARTESIAN_LIFT_ORIENTATION_TOLERANCE_RAD)
                        code = 'MUJOCO_COLLISION' if collision else 'MUJOCO_IK_FAILED' if cartesian_invalid else ''
                        row = dict(domain=domain, index=index, alpha=float(alpha), joint_positions_rad=q.tolist(),
                            position_error_from_nominal_m=position_error, orientation_error_from_nominal_rad=orientation_error,
                            contact_pairs=[dict(body1=c.first_body, body2=c.second_body, distance_m=c.distance_m) for c in contacts],
                            failure_code=code, real_mj_step_calls=0)
                        with self.timings.measure('serialization'):
                            encoded = json.dumps(row, allow_nan=False, separators=(',', ':'))+'\n'
                        with self.timings.measure('record_io'):
                            stream.write(encoded)
                        count += 1
                        if code:
                            failure = row
                            raise PredictionStop(code, domain+' lift reference rejected at sample '+str(index))
            finally:
                if any(not np.array_equal(before, current) for before, current in
                       zip(dynamic_before, (self.d.qpos, self.d.qvel, self.d.ctrl))):
                    raise PredictionStop('A_TWIN_KINEMATIC_STATE_LEAK', 'lift scratch checks changed dynamic state')
                evidence['path_checks'] = dict(samples=count, failure=failure,
                    trace=reference(path), target_hypothesis='predicted stationary close state',
                    dynamic_state_mutated=False, continuous_collision_certificate=False,
                    authenticated_dual_occupancy_proof=False)

    def lift(self, settled, close_samples):
        """Bounded Cartesian reference planning, followed only by real dynamics."""
        np, e = self.np, self.engine
        actual_start_tool = self.tool(self.d)
        start_tool = actual_start_tool.copy()
        self.phase = 'lift_reference_capture'
        self.lift_reference_evidence = dict(schema=1, diagnostic_only=self.diagnostic_lift_handoff,
            authenticated_mapped_execution=False, gate_qualification_eligible=not self.diagnostic_lift_handoff,
            source_step=self.steps, source_simulation_time_sec=float(self.d.time),
            measured_start_positions_rad=self.d.qpos[self.qadr[:6]].tolist(),
            actual_ctrl_hold_rad=self.d.ctrl[self.actuators[:6]].tolist(),
            unchanged_joint_speed_limit_rad_s=self.backend.max_lift_joint_speed_rad_s,
            unchanged_timestep_sec=float(self.m.opt.timestep), first_lift_step_executed=False)
        sample = self.capture_stable_prediction_reference() if self.diagnostic_lift_handoff else None
        if sample is not None:
            self.lift_reference_evidence['stable_capture'] = sample
        goal = self.p['trajectory'][3]
        end = np.asarray(goal['position_m'])
        end_rotation = e._quat_xyzw_to_matrix(goal['quaternion_xyzw'])
        normal = np.asarray(self.p['support_plane']['normal_base'])
        commanded = max(0., float((np.asarray(self.p['trajectory'][3]['position_m'])-np.asarray(self.p['trajectory'][2]['position_m']))@normal))
        start_object = self.d.xpos[self.target].copy()
        count = e._joint_limited_lift_sample_count(commanded, self.backend.lift_speed_m_s,
            self.m.opt.timestep, self.d.qpos[self.qadr[:6]], self.ik_rows[3][1]['joint_positions'],
            self.backend.max_lift_joint_speed_rad_s)
        scratch = self.backend._copy_data(self.m, self.d, kinematics_only=True)
        if not self.diagnostic_lift_handoff:
            # A position actuator continues from its actual desired hold.
            # Measured qpos is still the dynamic initial state, never reset.
            # Use the original Noetic reference-domain convention in scratch
            # geometry so the first command cannot jump to measured qpos.
            if not np.array_equal(self.targets[:6], self.d.ctrl[self.actuators[:6]]):
                raise PredictionStop('A_TWIN_REFERENCE_CAPTURE_CHANGED', 'actual ctrl and current hold differ')
            scratch.qpos[self.qadr[:6]] = self.targets[:6]
            self.mj.mj_forward(self.m, scratch)
            start_tool = self.tool(scratch)
        self.lift_reference_evidence.update(
            nominal_start_domain=('measured_with_diagnostic_frozen_offset' if self.diagnostic_lift_handoff
                                  else 'actual_position_actuator_hold'),
            actual_tool_at_lift_start=actual_start_tool.tolist(),
            nominal_reference_tool_at_start=start_tool.tolist(),
            measured_state_overwritten_for_handoff=False)
        alphas = np.linspace(0., 1., count)
        positions = [scratch.qpos[self.qadr[:6]].copy()]
        for alpha in alphas[1:]:
            rotation = e._slerp_rotation_matrix(start_tool[:3, :3], end_rotation, float(alpha))
            quat = np.empty(4)
            self.mj.mju_mat2Quat(quat, rotation.reshape(-1))
            pose = dict(position_m=((1.-alpha)*start_tool[:3, 3]+alpha*end).tolist(),
                quaternion_xyzw=[float(quat[1]), float(quat[2]), float(quat[3]), float(quat[0])])
            row, scratch = self.solve(scratch, pose, 'lift_cartesian_waypoint')
            if not row['success']:
                self.ik_rows.append(('lift_cartesian_waypoint', row))
                raise PredictionStop('MUJOCO_IK_FAILED', 'A exact tool0 lift waypoint IK failed')
            positions.append(np.asarray(row['joint_positions']))
        alphas, positions, _, reference_speed = e._time_scaled_joint_reference(alphas, positions,
            self.m.opt.timestep, self.backend.max_lift_joint_speed_rad_s)
        # The scalar twin speed is not sufficient: production J3/J4/J6 have
        # stricter limits. Preserve the path and import original retiming.
        from .prediction_timing import retime_prediction_reference
        with self.timings.measure('source_prediction_retiming'):
            try:
                alphas, positions, timing = retime_prediction_reference(alphas, positions,
                    float(self.m.opt.timestep), self.owner.params)
            except ValueError as exc:
                raise PredictionStop('MUJOCO_LIFT_JOINT_SPEED_CONTRACT', str(exc)) from exc
        self.lift_reference_evidence['source_controller_timing'] = timing
        reference_speed = max(timing['maximum_per_joint_sampled_speed_rad_s'])
        if reference_speed > self.backend.max_lift_joint_speed_rad_s+1e-9:
            raise PredictionStop('MUJOCO_LIFT_FAILED', 'bounded lift reference cannot meet original 0.08rad/s speed')
        commands = positions.copy()
        self.phase = 'lift_reference_mapping'
        self.lift_reference_evidence.update(nominal_start_rad=positions[0].tolist(),
            nominal_end_rad=positions[-1].tolist(), fixed_nominal_goal=deepcopy(goal),
            nominal_sample_count=len(positions), nominal_reference_speed_rad_s=float(reference_speed),
            unmapped_start_delta_rad=(positions[0]-self.targets[:6]).tolist(),
            unmapped_handoff_speed_rad_s=float(np.max(np.abs(positions[0]-self.targets[:6]))/self.m.opt.timestep))
        if sample is not None:
            with self.timings.measure('source_whole_curve_compensation'):
                try:
                    nominal, shifted, derivation = compensated_prediction_curve(positions,
                        self.m.opt.timestep, self.owner.fk, sample, goal)
                except ValueError as exc:
                    raise PredictionStop('A_TWIN_DIAGNOSTIC_REFERENCE_REJECTED', str(exc)) from exc
            commands = np.array([p.positions for p in shifted.joint_trajectory.points])
            self.lift_reference_evidence['source_derivation'] = derivation
            from .trajectory_component import wire
            for name, curve in (('nominal', nominal), ('command', shifted)):
                with self.timings.measure('serialization'):
                    raw = wire(curve)
                with self.timings.measure('record_io'):
                    path = self.output/('lift_'+name+'.bin')
                    with path.open('xb') as stream:
                        stream.write(raw)
                    self.lift_reference_evidence[name+'_trajectory'] = reference(path)
        deltas = np.diff(np.vstack((self.targets[:6], commands)), axis=0)
        peak_index, peak_joint = np.unravel_index(int(np.argmax(np.abs(deltas))), deltas.shape)
        handoff_speed = float(np.max(np.abs(deltas[0]))/self.m.opt.timestep)
        command_peak = float(np.max(np.abs(deltas))/self.m.opt.timestep)
        self.lift_reference_evidence.update(command_start_rad=commands[0].tolist(),
            command_end_rad=commands[-1].tolist(), initial_command_delta_rad=deltas[0].tolist(),
            initial_ctrl_handoff_speed_rad_s=handoff_speed,
            maximum_per_joint_step_delta_rad=np.max(np.abs(deltas), axis=0).tolist(),
            maximum_command_step_delta_rad=float(np.max(np.abs(deltas))),
            maximum_command_speed_rad_s=command_peak, maximum_delta_sample=int(peak_index),
            maximum_delta_joint=self.owner.arm_names[peak_joint],
            command_times_changed_for_handoff=False)
        if handoff_speed > self.backend.max_lift_joint_speed_rad_s+1e-9:
            raise PredictionStop('MUJOCO_LIFT_JOINT_SPEED_CONTRACT',
                'measured-state lift reference has no speed-valid handoff from the current ctrl hold')
        if command_peak > self.backend.max_lift_joint_speed_rad_s+1e-9:
            raise PredictionStop('MUJOCO_LIFT_JOINT_SPEED_CONTRACT', 'complete command curve exceeds unchanged joint speed')
        if np.any(np.max(np.abs(deltas), axis=0)/self.m.opt.timestep >
                  np.asarray(timing['velocity_limits_rad_s'])+1e-9):
            raise PredictionStop('MUJOCO_LIFT_JOINT_SPEED_CONTRACT', 'command curve exceeds original per-joint speed')
        with self.timings.measure('lift_reference_checks'):
            self.check_lift_reference_paths(alphas, positions, commands, start_tool, end, end_rotation)
        lost, streak, max_streak, opposed, actual_peak, tracking = 0, 0, 0, 0, 0., 0.
        lift_start_step = self.steps
        for alpha, q in zip(alphas, commands):
            target = self.targets.copy()
            target[:6] = q
            before_step = self.steps
            try:
                state = self.advance(target, 'lift', allow_finger=True)
            finally:
                if self.steps > before_step:
                    self.lift_reference_evidence['first_lift_step_executed'] = True
                    self.lift_reference_evidence['actual_lift_steps'] = self.steps-lift_start_step
                    if np.isfinite(self.d.qpos).all() and np.isfinite(self.d.qvel).all():
                        actual_peak = max(actual_peak, float(np.max(np.abs(self.d.qvel[self.dofs[:6]]))))
                        self.lift_reference_evidence.update(max_actual_joint_speed_rad_s=actual_peak,
                            measured_object_lift_m=float((self.d.xpos[self.target]-start_object)@normal),
                            measured_tool_lift_m=float((self.tool(self.d)[:3, 3]-actual_start_tool[:3, 3])@normal),
                            last_actual_step=self.steps, last_actual_qpos=self.d.qpos.tolist(),
                            last_actual_qvel=self.d.qvel.tolist(), last_actual_ctrl=self.d.ctrl.tolist())
            tracking = max(tracking, float(np.linalg.norm(self.tool(self.d)[:3, 3]-((1.-alpha)*start_tool[:3, 3]+alpha*end))))
            if state['classification']['two_sided']:
                opposed += 1
                streak = 0
            else:
                lost += 1
                streak += 1
                max_streak = max(max_streak, streak)
            self.lift_reference_evidence.update(two_sided_lift_samples=opposed,
                lost_contact_samples=lost, max_lost_contact_streak=max_streak,
                max_cartesian_tracking_error_m=tracking)
        grace = self.backend.lift_contact_loss_grace_steps
        retained = lost <= grace and max_streak <= grace
        delta = float((self.d.xpos[self.target]-start_object)@normal)
        speed_ok = max(reference_speed, command_peak, actual_peak) <= self.backend.max_lift_joint_speed_rad_s+1e-6
        success = e._lift_succeeded(delta, commanded, retained, speed_ok, self.backend.min_lift_success_m)
        code = ('' if success else 'MUJOCO_LIFT_JOINT_SPEED_CONTRACT' if not speed_ok else
                'MUJOCO_CONTACT_FAILED' if not retained else 'MUJOCO_LIFT_FAILED')
        reason = '' if success else 'predicted lift did not satisfy unchanged displacement/contact/speed contract'
        response = self.score(collision=True, contact=retained, lift=success, code=code, reason=reason)
        response['lift_evidence'] = dict(contract_version=1, object_lift_m=delta,
            commanded_lift_m=commanded, minimum_lift_m=self.backend.min_lift_success_m,
            two_sided_lift_samples=opposed, lost_contact_samples=lost, lift_sample_count=opposed+lost,
            max_lost_contact_streak=max_streak, contact_loss_grace_samples=grace,
            grip_target_inner_gap_m=self.p['gripper']['close_target_inner_gap_m'],
            preload_settle_samples=close_samples, settled_gripper_state=settled,
            max_prescribed_joint_speed_rad_s=float(reference_speed),
            max_command_joint_speed_rad_s=command_peak,
            max_actual_joint_speed_rad_s=actual_peak, initial_ctrl_handoff_speed_rad_s=handoff_speed,
            dynamic_state_prescribed=False,
            actual_tool_lift_m=float((self.tool(self.d)[:3, 3]-actual_start_tool[:3, 3])@normal),
            max_cartesian_tracking_error_m=tracking,
            final_cartesian_tracking_error_m=float(np.linalg.norm(self.tool(self.d)[:3, 3]-end)),
            final_cartesian_orientation_error_rad=float(np.linalg.norm(e._orientation_error(self.tool(self.d)[:3, :3], end_rotation))))
        self.stages.append('lift_diagnostics_completed')
        return response

    def close(self):
        if (getattr(self,'constraint_diagnostics_policy','all_steps')=='phase_and_terminal'
                and self.steps>self.last_constraint_step and self.last is not None
                and self.last['simulation_time_sec']==float(self.d.time)):
            # Only the current measured state is eligible. A numeric failure
            # before measurement retains invalid_dynamic_state.npz instead.
            self.record_constraint_diagnostics()
        if getattr(self,'display',None) is not None:
            self.display.finish()
        if self.trace:
            self.trace.close()
        if self.constraint_trace:
            self.constraint_trace.close()

    def summary(self, response):
        state = self.np.empty(self.mj.mj_stateSize(self.m, self.mj.mjtState.mjSTATE_INTEGRATION))
        self.mj.mj_getState(self.m, self.d, state, self.mj.mjtState.mjSTATE_INTEGRATION)
        state_path = self.output/'final_state.bin'
        with self.timings.measure('record_io'):
            with state_path.open('xb') as stream:
                stream.write(state.tobytes())
            state_ref = reference(state_path)
        lift_reference = None
        if hasattr(self, 'lift_reference_evidence'):
            self.lift_reference_evidence.update(failure_code=response.get('failure_code', ''),
                failure_reason=response.get('failure_reason', ''), final_phase=self.phase,
                last_completed_step=self.steps)
            with self.timings.measure('record_io'):
                path = self.output/'lift_reference.json'
                write_new(path, self.lift_reference_evidence)
                lift_reference = reference(path)
        result = dict(prediction_mj_step_calls=self.steps, prediction_model=self.model_ref,
            simulation_time_sec=float(self.d.time) if math.isfinite(float(self.d.time)) else None,
            physics_step_wall_sec=self.step_wall_ns/1e9,
            qpos_written_during_dynamic_steps=False, stages_completed=list(self.stages),
            final_state=state_ref, final_state_sha256=state_ref['sha256'],
            final_state_dtype=str(state.dtype), final_state_shape=list(state.shape),
            control_rejection=reference(self.output/'control_rejection.json')
                if (self.output/'control_rejection.json').exists() else None,
            lift_reference=lift_reference,
            constraint_diagnostics=reference(self.constraint_trace_path),
            constraint_diagnostic_rows=self.constraint_rows,
            constraint_diagnostics_policy=getattr(self,'constraint_diagnostics_policy','all_steps'),
            constraint_model_snapshot=reference(self.output/'constraint_model_snapshot.json'),
            trace=reference(self.trace_path),
            trace_writer_metrics=self.trace.metrics() if hasattr(self.trace,'metrics') else None,
            constraint_writer_metrics=self.constraint_trace.metrics() if hasattr(self.constraint_trace,'metrics') else None,
            trace_encoding='gzip UTF-8 JSONL, every physical step, lossless')
        if self.trajectory_horizon:
            result['simulation_horizon'] = self.simulation_horizon
        return result


def qualification_checks(reports):
    """Require observed positives/repeatability AND a real collision rejection."""
    if len(reports) != 3:
        return dict(qualified=False, reason='three finite qualification cases are required')
    first, repeated, negative = reports
    def within_deadline(report):
        values = [report.get(k) for k in ('wall_sec','return_wall_sec','timeout_sec')]
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
            return False
        wall,returned,budget = values
        return 0. <= wall <= returned <= budget <= 120. and budget > 0.
    checks = dict(
        controller_scope_eligible=all(r.get('diagnostic_lift_handoff', False) is False
            and r.get('response', {}).get('a_prediction', {}).get('diagnostic_lift_handoff', False) is False
            for r in reports),
        binding_equal=all(r.get('binding') == first.get('binding') for r in reports),
        positive_gate=all(r.get('original_gate', {}).get('ok') is True for r in (first, repeated)),
        positive_actual_steps=all(r.get('prediction_mj_step_calls', 0) > 0 for r in (first, repeated)),
        positive_complete_diagnostics=all('lift_diagnostics_completed' in r.get('stages_completed', []) for r in (first, repeated)),
        repeat_same_input=first.get('request', {}).get('sha256') == repeated.get('request', {}).get('sha256'),
        repeat_same_final_state=bool(first.get('final_state_sha256')) and first.get('final_state_sha256') == repeated.get('final_state_sha256'),
        repeat_same_verdict=first.get('response', {}).get('simulation_ok') == repeated.get('response', {}).get('simulation_ok'),
        negative_collision=negative.get('response', {}).get('failure_code') == 'MUJOCO_COLLISION',
        negative_rejected=negative.get('original_gate', {}).get('ok') is False,
        negative_actual_steps=negative.get('prediction_mj_step_calls', 0) > 0,
        original_deadlines_met=all(within_deadline(r) for r in reports),
        dynamic_state_not_prescribed=all(r.get('qpos_written_during_dynamic_steps') is False for r in reports))
    return dict(qualified=all(checks.values()), checks=checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('diagnostic', 'qualify', 'seal'))
    parser.add_argument('--run-directory', type=Path)
    parser.add_argument('--scene-manifest', type=Path)
    parser.add_argument('--parameter-record', type=Path)
    parser.add_argument('--request', type=Path)
    parser.add_argument('--collision-request', type=Path)
    parser.add_argument('--now-sec', type=float,
        help='recorded request reception source time; never replace its snapshot stamp')
    parser.add_argument('--timeout-sec', type=float, default=40.)
    parser.add_argument('--diagnostic-lift-handoff', action='store_true',
        help='diagnostic only: original pure whole-curve frozen-offset arithmetic over continuous prediction states')
    parser.add_argument('--display-run-id',help='one diagnostic real-state display, never remote control')
    parser.add_argument('--diagnostic-contact-handoff',action='store_true',
        help='diagnostic-only original whole-curve approach/grasp compensation; requires diagnostic lift flag')
    args = parser.parse_args()
    if args.operation == 'seal':
        if args.diagnostic_lift_handoff:
            raise ValueError('diagnostic-only controller assumption cannot be sealed')
        if args.run_directory is None:
            raise ValueError('a completed isolated qualification run is required')
        print(json.dumps(seal_qualification(args.run_directory)))
        return
    if any(getattr(args, name) is None for name in ('scene_manifest', 'parameter_record', 'request', 'now_sec')):
        raise ValueError('scene manifest, parameter record, request and recorded reception time are required')
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    if args.diagnostic_lift_handoff and args.operation != 'diagnostic':
        raise ValueError('diagnostic-only controller assumption is ineligible for gate qualification')
    if args.display_run_id and args.operation!='diagnostic':
        raise ValueError('display capture is restricted to one bounded diagnostic')
    if args.diagnostic_contact_handoff and (args.operation!='diagnostic' or not args.diagnostic_lift_handoff):
        raise ValueError('contact handoff experiment is diagnostic only and ineligible for qualification')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    owner = ADynamicTwinEvaluator(scene_manifest=reference(args.scene_manifest),
        parameter_record=reference(args.parameter_record))
    if args.operation == 'qualify' and args.collision_request is None:
        raise ValueError('qualification requires a separately frozen collision-negative request')
    cases = [('diagnostic', args.request)] if args.operation == 'diagnostic' else [
        ('positive', args.request), ('repeat', args.request), ('collision_negative', args.collision_request)]
    entries, reports = [], []
    for role, path in cases:
        payload = json.loads(path.read_bytes())
        destination = output/role
        requested_at=time.monotonic()
        owner.evaluate(payload, now_sec=args.now_sec, timeout_sec=args.timeout_sec, output=destination,
            diagnostic_lift_handoff=args.diagnostic_lift_handoff,display_run_id=args.display_run_id,
            diagnostic_contact_handoff=args.diagnostic_contact_handoff,
            cancel_requested=lambda:(output/'display_stop.json').exists())
        return_wall=time.monotonic()-requested_at
        result = reference(destination/'result.json')
        report=json.loads(checked_path(result).read_bytes())
        report['return_wall_sec']=return_wall
        reports.append(report)
        entries.append(dict(role=role, original_request=reference(path), result=result,return_wall_sec=return_wall))
    if args.operation == 'qualify':
        checks = qualification_checks(reports)
        write_new(output/'qualification.json', dict(schema=1, kind='a_dynamic_twin_qualification',
            binding=owner.binding, cases=entries, hardware_qualified=False, full_task_success=None, **checks))
    print(json.dumps(dict(operation=args.operation, cases=entries,
        qualified=qualification_checks(reports)['qualified'] if args.operation == 'qualify' else False,
        full_task_success=None), ensure_ascii=False))


if __name__ == '__main__':
    main()
