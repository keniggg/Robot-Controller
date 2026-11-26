"""One bounded initial-contact placement experiment, disabled by default.

Install on the already constructed isolated remote node before its worker
starts. The actual original retry runs first. This separate branch only uses
an authenticated initial-view terminal failure to propose a translation;
registration remains NOT_EVALUATED. It never edits production source, moves
the observed target, changes following bias, or authorizes execution.

One prepared request gets ONE recipe, for ONE original plan, and at most TWO
full admissions (selection and one same-source publication rebuild). A failed
recipe is not retried. Every admission runs new original geometry and the full
contact sequence service. Existing downstream task and twin gates are intact.
"""
from copy import deepcopy
from dataclasses import asdict
import inspect
import math
from pathlib import Path
import threading

from .evidence import digest, reference, write_new
from .frozen_collision_replay import bound_output


WORKSPACE = Path(__file__).resolve().parents[1]
POLICY = 'isolated_initial_contact_one_balanced_translation_v1'
OPERATION = 'isolated_initial_contact_balanced_strict_sequence'
REGISTRATION_ZERO_FIELDS = (
    'refinement_inlier_count', 'refinement_overlap_fraction', 'refinement_rmse_m',
    'refinement_translation_m', 'refinement_rotation_deg', 'fused_view_count')
CHANGED_FIELDS = ('poses', 'required_open_width_m', 'contact_geometry_evidence', 'plan_id')


def _api(node):
    """Use the real inherited production types/functions, including mixins."""
    names = ('CandidateGateResult', 'CandidateContractError', 'MoveItResult',
             'StreamResultCancelled', 'compute_plan_id', 'frozen_contact_geometry',
             'evaluate_contact_height_margin', 'wire_digest', 'CONTACT_EXECUTION_PLAN')
    for cls in type(node).__mro__:
        method = cls.__dict__.get('_contact_height_window_retry')
        context = getattr(method, '__globals__', {})
        if all(name in context for name in names):
            return {name: context[name] for name in names}
    raise ValueError('original complete contact-rebuild API unavailable')


def _source_references(node):
    relative = (
        'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
        'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
        'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py',
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_lateral_placement.py',
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_height_margin.py',
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_sequence_precheck.py',
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py',
        'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/finger_cad_separation.py')
    original = node._contact_height_window_retry
    source = Path(inspect.getsourcefile(original)).resolve(strict=True)
    if WORKSPACE / 'src' not in source.parents:
        raise ValueError('retry hook is not the original local production method')
    return dict(variant=reference(__file__), production=[reference(WORKSPACE/p) for p in relative],
                wrapped_owner=original.__func__.__qualname__, wrapped_source=reference(source))


def _invariants(candidate, source, displacement):
    """Only tool positions, measured width/evidence and plan hash may differ."""
    import numpy as np
    restored = deepcopy(candidate)
    for name in CHANGED_FIELDS:
        setattr(restored, name, deepcopy(getattr(source, name)))
    if restored != source or len(candidate.poses) != 4 or len(source.poses) != 4:
        raise ValueError('target/source/registration fields changed during rebuild')
    for before, after in zip(source.poses, candidate.poses):
        delta = [getattr(after.position, k)-getattr(before.position, k) for k in 'xyz']
        if before.orientation != after.orientation or not np.allclose(delta, displacement, rtol=0., atol=1e-12):
            raise ValueError('rebuild is not the one proposed common translation')


class _Branch:
    def __init__(self, node, api, output):
        self.node, self.api, self.output = node, api, output
        self.owner = None
        self.request_binding = None
        self.recipe = None
        self.sequence = 0
        self.lock = threading.RLock()

    def _eligibility(self, plan, prepared, runtime, result, deadline):
        node, api = self.node, self.api
        failure = runtime.get('contact_sequence_precheck')
        stable = getattr(runtime.get('scored_candidate'), 'stable_candidate', None)
        if (not isinstance(result, api['MoveItResult']) or result.reachable is not False
                or result.failure_code != 'CONTACT_SEQUENCE_PRECHECK_FAILED'):
            return 'failure_code'
        if (not isinstance(failure, dict) or failure.get('success') is not False
                or failure.get('scope') != 'read_only_candidate_constant_bias_prediction'
                or failure.get('execution_authorized') is not False
                or failure.get('failed_stage') != 'grasp'
                or not str(failure.get('reason', '')).startswith(
                    'predicted_command continuous geometry: target OBB collision at ')):
            return 'failure_contract'
        if (failure.get('plan_id') != plan.plan_id
                or runtime.get('validated_contact_precheck_plan_id') != plan.plan_id
                or runtime.get('validated_contact_precheck_failure') != failure
                or failure.get('failure_code') != result.failure_code
                or failure.get('reason') != result.reason
                or not isinstance(failure.get('contact_terminal_failure'), dict)):
            return 'unvalidated_same_plan_terminal_failure'
        if (getattr(stable, 'candidate_source', '') != 'tabletop_geometry'
                or plan.model_choice != 'unknown_tabletop'
                or plan.diagnostic != api['CONTACT_EXECUTION_PLAN']):
            return 'candidate_or_plan_kind'
        if (plan.refinement_status != 'NOT_EVALUATED'
                or any(getattr(plan, key) != 0 for key in REGISTRATION_ZERO_FIELDS)
                or plan.refinement_source_clipped is not False
                or getattr(node, '_latest_registration_evidence', None) is not None
                or runtime.get('contact_registration_transform') is not None):
            return 'registration_evidence_is_not_initial_view'
        if (getattr(node, '_observe_return_phase', None) != 'initial_contact'
                or not node._observe_return_selected()
                or not node._direct_near_field_active(prepared)):
            return 'not_initial_contact'
        view = node._multiview_surface_audit()
        if (view.get('evidence_kind') != 'current_view_only'
                or view.get('cross_view_registration_performed') is not False):
            return 'current_view_provenance'
        if (not math.isfinite(deadline) or deadline <= 0.
                or node._contact_height_recipe_request_binding(prepared) is None):
            return 'request_binding_or_deadline'
        if plan.plan_id != api['compute_plan_id'](plan):
            return 'original_plan_hash'
        return None

    def propose(self, plan, prepared, runtime, result, deadline):
        import numpy as np
        node, api = self.node, self.api
        audit = dict(schema=1, policy=POLICY, original_plan_id=str(plan.plan_id),
            source_stamp_ns=plan.header.stamp.to_nsec(), deadline_sec=deadline,
            maximum_unique_proposals_per_request=1, maximum_admissions_per_recipe=2,
            deadline_extended=False, strict_result_reused=False, accepted=False,
            execution_authorized=False, physical_success=False,
            registration_forged=False, target_relocated=False, bias_modified=False)
        callback_errors = []

        def current():
            # Preserve cancellation and owner-check exception identity.
            try:
                node._require_current_contact_precheck_phase(prepared, deadline)
                now = node._execution_plan_validity_now_sec()
                if (not math.isfinite(now) or now >= deadline
                        or node._direct_near_field_deadline_gate(prepared)() is not True):
                    raise api['CandidateContractError']('MOVEIT_TIMEOUT', 'original initial-contact deadline consumed')
                if getattr(node, '_stream_condition', None) is not None:
                    node._require_stream_ticket_current(prepared.ticket)
            except Exception as exc:
                callback_errors.append(exc)
                raise

        try:
            reason = self._eligibility(plan, prepared, runtime, result, deadline)
            if reason:
                audit['reason'] = reason
                return None
            current()
            parameters = node._contact_height_recipe_parameters()
            if parameters['limit'] is None:
                audit['reason'] = 'original contact-height evidence limit unavailable'
                return None
            binding = node._contact_height_recipe_request_binding(prepared)
            audit.update(request_binding=list(binding), source_wire_sha256=api['wire_digest'](plan),
                         baseline_failure_sha256=digest(runtime['contact_sequence_precheck']))
            if self.request_binding != binding:
                self.owner, self.request_binding, self.recipe = prepared, binding, None
            elif self.owner is not prepared:
                audit['reason'] = 'same request acquired a different prepared owner'
                return None
            recipe = self.recipe
            if recipe is None:
                # Claim the one request slot before attempting any proposal.
                recipe = self.recipe = dict(source=deepcopy(plan), binding=binding,
                    parameters=deepcopy(parameters), admissions=0, selected=False,
                    failure=deepcopy(runtime['contact_sequence_precheck']))
                geometry = api['frozen_contact_geometry'](plan, parameters['config'], parameters['opening'])
                transform, placement = node._contact_lateral_window_proposal(
                    plan, recipe['failure'], geometry, parameters)
                recipe['placement'] = deepcopy(placement)
                audit['placement'] = deepcopy(placement)
                if transform is None:
                    audit['reason'] = 'original lateral proposal rejected its bound inputs'
                    return None
                transform = np.asarray(transform, dtype=float)
                original = np.asarray(geometry['planned_T_base_tool0'])
                delta = np.asarray(placement['translation_base_m'], dtype=float)
                normal = np.asarray(geometry['support_normal_base'])
                if (transform.shape != (4, 4) or delta.shape != (3,)
                        or not np.all(np.isfinite(transform)) or not np.all(np.isfinite(delta))
                        or placement.get('proposed') is not True
                        or placement.get('normal_translation_m') != 0.
                        or not 0. < float(np.linalg.norm(delta)) <= parameters['policy']['maximum_translation_m']
                        or abs(float(normal @ delta)) > 1e-12
                        or not np.allclose(transform[:3, :3], original[:3, :3], rtol=0., atol=1e-12)
                        or not np.allclose(transform[:3, 3]-original[:3, 3], delta, rtol=0., atol=1e-12)):
                    raise ValueError('original proposal is not a bounded support-tangent translation')
                recipe['displacement'] = delta.copy()
            else:
                if (recipe['source'] != plan or recipe['binding'] != binding
                        or recipe['parameters'] != parameters or not recipe['selected']
                        or recipe['admissions'] >= 2):
                    audit['reason'] = 'single request recipe exhausted or source changed'
                    return None
            recipe['admissions'] += 1
            audit.update(geometry_recipe_revalidation=recipe['admissions'] > 1,
                admission_index=recipe['admissions'], placement=deepcopy(recipe['placement']),
                proposal_source_failure=deepcopy(recipe['failure']),
                proposal_source_failure_sha256=digest(recipe['failure']))
            delta = recipe['displacement']
            candidate, candidate_runtime = deepcopy(plan), dict(runtime)
            for pose in candidate.poses:
                for axis, value in zip('xyz', delta):
                    setattr(pose.position, axis, getattr(pose.position, axis)+float(value))
            current()
            sequence = node._rich_plan_execution_sequence(candidate)
            gate = node._registered_sequence_geometry_gate(candidate, prepared, candidate_runtime, sequence)
            audit['geometry_gate'] = asdict(gate) if isinstance(gate, api['CandidateGateResult']) else None
            if not isinstance(gate, api['CandidateGateResult']) or gate.ok is not True:
                audit['reason'] = 'original complete geometry gate rejected translation'
                return None
            candidate.required_open_width_m = float(gate.required_open_width_m)
            node._freeze_final_contact_evidence(candidate, candidate_runtime)
            candidate.plan_id = api['compute_plan_id'](candidate)
            _invariants(candidate, plan, delta)
            if candidate.plan_id == plan.plan_id:
                raise ValueError('translated candidate did not acquire a new plan ID')
            geometry = api['frozen_contact_geometry'](candidate, parameters['config'], parameters['opening'])
            height = api['evaluate_contact_height_margin'](
                translation_evidence_limit_m=parameters['limit'],
                actual_T_base_tool0=geometry['planned_T_base_tool0'], **geometry)
            audit['contact_height_margin'] = height
            if height.get('ok') is not True:
                audit['reason'] = 'new contact evidence failed original height margin'
                return None
            node._check_refinement_candidate_continuity(candidate, prepared, candidate_runtime)
            node._reject_inevitable_contact_goal(candidate, candidate_runtime, OPERATION)
            stages = tuple((name, getattr(sequence, name)) for name in ('pregrasp', 'approach', 'grasp', 'lift'))
            current()
            before_wire = api['wire_digest'](candidate)
            checked, metrics = node._final_contact_sequence_evaluation(
                candidate, stages, prepared, candidate_runtime, OPERATION, deadline_sec=deadline)
            audit.update(candidate_plan_id=str(candidate.plan_id), candidate_wire_sha256=before_wire,
                strict_result=asdict(checked) if isinstance(checked, api['MoveItResult']) else None,
                contact_sequence_precheck=deepcopy(candidate_runtime.get('contact_sequence_precheck')))
            if not (isinstance(checked, api['MoveItResult']) and all(getattr(checked, key) is True
                    for key in ('reachable', 'collision_free', 'within_joint_limits', 'ik_valid', 'planning_success'))):
                audit['reason'] = 'fresh original complete contact sequence rejected translation'
                return None
            current()
            _invariants(candidate, plan, delta)
            if api['wire_digest'](candidate) != before_wire:
                raise ValueError('candidate changed across fresh original full sequence check')
            node._check_refinement_candidate_continuity(candidate, prepared, candidate_runtime)
            recipe['selected'] = True
            audit.update(accepted=True, reason='candidate passed fresh original gates; execution remains downstream',
                source_fields_unchanged=True, registration_status=candidate.refinement_status)
            candidate_runtime['final_registered_geometry_gate'] = asdict(gate)
            candidate_runtime['final_contact_height_margin'] = height
            candidate_runtime['isolated_initial_contact_variant'] = audit
            return candidate, sequence, checked, metrics, candidate_runtime
        except Exception as exc:
            audit.update(reason=str(exc), exception_type=type(exc).__name__)
            if isinstance(exc, api['StreamResultCancelled']) or (callback_errors and exc is callback_errors[-1]):
                raise
            return None
        finally:
            runtime['isolated_initial_contact_variant'] = audit
            self.sequence += 1
            write_new(self.output/('%06d.json' % self.sequence), audit)


def install(node, output, *, enabled=False):
    """Return restore(); a disabled call performs no imports, writes or patch."""
    if enabled is not True:
        return lambda: None
    root = bound_output()
    output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('variant audit output must be inside the verified isolated output')
    original = node._contact_height_window_retry
    if getattr(original, '__isolated_initial_contact_variant__', False):
        raise ValueError('initial-contact variant already installed')
    api, sources = _api(node), _source_references(node)
    output.mkdir()
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, sources=sources,
        enabled=True, maximum_unique_proposals_per_request=1, maximum_admissions_per_recipe=2,
        hook='instance original-first _contact_height_window_retry',
        validation_order_changed=False, gates_changed=False, production_files_changed=False,
        mandatory_twin_unchanged=True, physical_parameters_changed=False,
        hardware_deployment_allowed=False, proven_improvement=False))
    branch = _Branch(node, api, output)
    had_instance = '_contact_height_window_retry' in vars(node)
    prior_instance = vars(node).get('_contact_height_window_retry')

    def retry(plan, prepared, runtime, result, deadline_sec, preferred_recipe=None, skip_proposal_indices=()):
        with branch.lock:
            alternative = original(plan, prepared, runtime, result, deadline_sec,
                preferred_recipe=preferred_recipe, skip_proposal_indices=skip_proposal_indices)
            if alternative is not None or preferred_recipe is not None or skip_proposal_indices:
                return alternative
            return branch.propose(plan, prepared, runtime, result, deadline_sec)
    retry.__isolated_initial_contact_variant__ = True
    node._contact_height_window_retry = retry

    def restore():
        if node._contact_height_window_retry is not retry:
            raise RuntimeError('cannot restore over another retry hook')
        if had_instance:
            node._contact_height_window_retry = prior_instance
        else:
            del node._contact_height_window_retry
    return restore
