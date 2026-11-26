"""Source-joined, identity-only computation wait at a qualified observation.

The old view remains historical session evidence. Geometry, candidate caches,
and every ticket made before a pending interval are revoked independently.
Only a fresh measured three-topic join can resume ordinary planning.
"""
from copy import deepcopy
from collections import deque
import hashlib
import json
import time

import numpy as np
import rospy
from sensor_msgs.msg import JointState

from .station_compute_reacquisition import (
    validate_contract, validate_registration, validate_recovery_parent)
from .unknown_pending_identity import reference_binding
from .rgb_observation_source import bracket_feedback


CODE = 'TARGET_PROCESSING_PENDING'


class StationComputeWaitRemoteMixin:
    def _reset_station_compute_wait(self):
        self._station_compute_reference = None
        self._station_compute_pending = False
        self._station_compute_retired = False
        self._station_compute_cutoff_ns = 0
        self._station_compute_objects = {}
        self._station_compute_masks = {}
        self._station_compute_status = {}
        self._station_compute_phase = None
        self._station_compute_task_state = ''
        self._station_compute_feedback = deque(maxlen=128)

    def _setup_station_compute_io(self):
        self._station_compute_feedback_sub = rospy.Subscriber(
            '/alicia_d/accepted_joint_states', JointState,
            self._station_compute_accepted_cb, queue_size=128)

    def _station_compute_scope(self):
        request = getattr(self, '_measurement_remote_request', None) or {}
        phase = getattr(self, '_station_compute_phase', None)
        internal_phase = getattr(self, '_observe_return_phase', '')
        planning_station = (internal_phase == 'observing_contact'
            or (internal_phase == 'observation_prefix'
                and getattr(self, '_observe_return_pending_supplement', None) is not None
                and (getattr(self, '_observe_return_session', None) or {}).get('phase') == 'observing'))
        return bool(getattr(self, '_mode_ready', False)
            and (self._mode_selection or {}).get('mode') == 'unknown'
            and (self._mode_selection or {}).get('strategy') == 'observe_return'
            and getattr(self, 'streaming_enabled', False)
            and planning_station
            and not getattr(self, '_observe_return_paused', True)
            and not getattr(self, '_observe_return_diagnostic_observation_only', True)
            and self._station_compute_task_state == 'PLAN_PREGRASP'
            and request.get('state') == 'qualified'
            and request.get('motion_kind') == 'observation'
            and phase is not None and phase.active
            and phase.planning_stage == 'contact_replan'
            and self._unknown_identity_pending is None
            and self._unknown_identity_retired_selection != self._mode_selection)

    def _station_compute_context(self, contract):
        if not self._station_compute_scope() or not self._selection_is_current():
            raise ValueError('station_compute_wait_scope_changed')
        if rospy.get_param('/gui/joint_direct_mode', False) is not False:
            raise ValueError('station_compute_wait_manual_takeover')
        binding = contract['binding']
        request = self._measurement_remote_request
        session = self._observe_return_session or {}
        phase = self._station_compute_phase
        identity = self._current_stream_target_identity()
        if (binding['selection'] != self._mode_selection
                or any(binding[key] != request.get(key) for key in (
                    'lease_id', 'session_id', 'view_plan_id', 'view_index',
                    'target_epoch', 'target_track_id', 'control_epoch_ns'))
                or any(binding[key] != session.get(key) for key in (
                    'session_id', 'view_plan_id', 'view_index', 'target_epoch', 'target_track_id'))
                or request['deadline_ns'] != contract['session_deadline_ns']
                or session.get('deadline_ns') != contract['session_deadline_ns']
                or identity.epoch != binding['target_epoch']
                or identity.track_id != binding['target_track_id']
                or self._measurement_remote_epoch_ns != binding['control_epoch_ns']
                or phase.phase_id != binding['phase_id']
                or phase.header.stamp.to_nsec() != binding['phase_started_ns']
                or phase.reference_source_stamp.to_nsec() != binding['phase_reference_source_ns']
                or phase.deadline.to_nsec() != contract['phase_deadline_ns']
                or phase.reference_target_track_id != binding['target_track_id']
                or not phase.reference_center_valid
                or binding['phase_reference_source_ns'] < request['source_stamps_ns'][-1]
                or (self._measurement_remote_reference or {}).get('binding') != binding['reference_binding']):
            raise ValueError('station_compute_wait_owner_changed')
        if self._observe_return_phase == 'observation_prefix':
            supplement = self._observe_return_pending_supplement or {}
            if (any(supplement.get(k) != binding[k] for k in (
                    'session_id', 'target_epoch', 'target_track_id'))
                    or supplement.get('previous_view_index') != binding['view_index']
                    or supplement.get('view_index') != binding['view_index'] + 1
                    or supplement.get('deadline_ns') != contract['session_deadline_ns']
                    or supplement.get('contact_or_motion_authorized') is not False):
                raise ValueError('station_compute_wait_supplement_binding_changed')
        self._station_compute_check_joints(binding)

    def _station_compute_check_joints(self, binding, source_ns=None):
        epoch = binding['control_epoch_ns']
        rows = [(ns, q) for ns, q in self._station_compute_feedback if ns >= epoch]
        now = int(self._ros_source_clock_ns())
        q_station = np.asarray(binding['station_q_rad'])
        since = self._measurement_remote_request['source_stamps_ns'][-1]
        measured = [q for ns, q in rows if ns >= since]
        if (not rows or not 0 <= now - max(ns for ns, _ in rows) < 800_000_000
                or not measured or any(np.max(np.abs(q-q_station)) > .004 for q in measured)):
            raise ValueError('station_compute_wait_station_moved_or_feedback_stale')
        if source_ns is not None:
            q, before, after = bracket_feedback(rows, source_ns, epoch)
            if any(np.max(np.abs(np.asarray(v)-q_station)) > .004 for v in (q, before[1], after[1])):
                raise ValueError('station_compute_wait_source_station_changed')

    def _station_compute_accepted_cb(self, msg):
        if msg.header.frame_id != 'sdk_measured' or not hasattr(self, '_stream_condition'):
            return
        with self._stream_condition, self._geometry_state_guard():
            try:
                names = [str(name).lower() for name in msg.name]
                if len(names) != len(set(names)) or len(names) != len(msg.position):
                    raise ValueError('station_compute_wait_invalid_feedback')
                values = dict(zip(names, msg.position))
                q = np.asarray([values['joint%d' % n] for n in range(1, 7)], dtype=float)
                ns = msg.header.stamp.to_nsec()
                if ns <= 0 or not np.isfinite(q).all():
                    raise ValueError('station_compute_wait_invalid_feedback')
                self._station_compute_feedback.append((ns, q.copy()))
                if self._station_compute_scope():
                    if self._station_compute_reference is not None:
                        binding = self._station_compute_reference['contract']['binding']
                        since = self._measurement_remote_request['source_stamps_ns'][-1]
                        if ns >= since and np.max(np.abs(q-np.asarray(binding['station_q_rad']))) > .004:
                            raise ValueError('station_compute_wait_station_moved')
            except (ValueError, KeyError, TypeError) as exc:
                if self._station_compute_reference is not None:
                    self._station_compute_retire(str(exc))

    def _measurement_remote_context(self, request):
        if request.get('state') == 'executing' and self._station_compute_pending:
            raise ValueError('station_compute_wait_movement_while_pending')
        return super()._measurement_remote_context(request)

    def _measurement_remote_ack(self, request, accepted=True, reason='OK', qualified=False):
        # Original movement admission has completed all its checks. Disarm
        # before publishing its ACK, not on a later state/feedback callback.
        if accepted and request.get('state') == 'executing':
            self._station_compute_reference = None
        return super()._measurement_remote_ack(request, accepted, reason, qualified)

    def _station_compute_retire(self, reason):
        self._station_compute_reference = None
        self._station_compute_pending = False
        self._station_compute_retired = True
        self._unknown_identity_retire('station computation wait: ' + str(reason))

    def _station_compute_quarantine(self, source_ns=None):
        reference = self._station_compute_reference
        if reference is None:
            return
        self._station_compute_cutoff_ns = max(self._station_compute_cutoff_ns,
            reference['contract']['source_ns'], int(self.last_submitted_stamp_ns),
            int(source_ns or 0))
        if self._station_compute_pending:
            return
        self._station_compute_pending = True
        request_id = self._pending_request_id
        self.inference_coordinator.reset_target_epoch(self.target_instance_epoch)
        self._pending_request_id = None
        if request_id is not None:
            claimed = self._claim_terminal_request_locked(request_id, CODE)
            self._emit_pending_drop_metrics(request_id, CODE, terminal_claimed=claimed)
        self._geometry_invalidation_generation = int(getattr(self, '_geometry_invalidation_generation', 0)) + 1
        self._last_geometry_invalidation_code = CODE
        self._clear_geometry_cache()
        self._near_field_request_plan_cache = {}
        self._candidate_plan_metrics = {}
        self._direct_near_field_submission_generation = None
        original = self._observe_return_original
        geometry = original.geometry_estimate_to_message(
            self._invalid_geometry_estimate(CODE, 'waiting for a fresh complete station measurement', ''),
            stamp=self._safe_time(), target_identity=self._current_stream_target_identity())
        # ObjectGeometry has no separate source-contract field. Carry this
        # non-executable invalidation's exact registered owner in its reason;
        # a wall-clock header alone cannot distinguish late old notifications.
        source_status = self._station_compute_status.get(reference['contract']['source_ns'], {})
        chain = deepcopy(source_status.get('station_compute_recovery_chain'))
        if isinstance(chain, list):
            if not chain or chain[-1] != reference['contract']:
                chain.append(deepcopy(reference['contract']))
            chain = chain[-32:]
        else:
            chain = None
        geometry.failure_reason = CODE + ': ' + json.dumps(dict(
            station_compute_wait=reference['contract'],
            station_compute_recovery_chain=chain), sort_keys=True, separators=(',', ':'))
        self.latest_object_geometry = deepcopy(geometry)
        self.previous_object_axes_base = None
        self._latest_preview_gate_audit_report = None
        self._publish_invalidation_safely(self.geometry_pub, geometry, 'object geometry')
        preview = original.Grasp6DPlan()
        preview.header = deepcopy(geometry.header)
        preview.valid = False
        preview.candidate_source = 'near_field_pending'
        preview.diagnostic = CODE + ': current geometry expired; identity only'
        legacy = original.PoseArray(); legacy.header = deepcopy(preview.header)
        # This publishes only the non-executable preview. The old FAR_FIELD
        # message is retained solely as a session/history link, not reissued.
        # Invalidation already holds stream->geometry. Do not acquire the
        # worker's mode-work lock here (the worker takes work->stream).
        original.RemoteGrasp6DNode._publish_preview_plan(self, preview, legacy)
        self._stream_condition.notify_all()

    def _station_compute_tick_locked(self):
        # Ticket/publication entry points already own stream, but not always
        # geometry. Keep invalidation and deadline checks in the same order.
        with self._geometry_state_guard():
            return self._station_compute_tick_geometry_locked()

    def _station_compute_tick_geometry_locked(self):
        reference = getattr(self, '_station_compute_reference', None)
        if reference is None:
            return False
        if not self._station_compute_scope():
            if self._station_compute_pending:
                self._station_compute_retire('pending station context changed')
            else:
                # CONTACT/motion leaves this exception before any action. Its
                # original frozen-contact loss rules continue unchanged.
                self._station_compute_reference = None
            return False
        try:
            self._station_compute_context(reference['contract'])
            now = int(self._ros_source_clock_ns())
            mono = time.monotonic()
            if now < reference['last_now_ns'] or mono >= reference['identity_monotonic']:
                raise ValueError('station_compute_wait_clock_or_deadline')
            reference['last_now_ns'] = now
            state = validate_contract(reference['contract'],
                binding=reference['contract']['binding'], now_ns=now)
            if state == 'PENDING' or mono >= reference['geometry_monotonic']:
                self._station_compute_quarantine()
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            self._station_compute_retire(str(exc))
        return self._station_compute_pending

    def _station_compute_poll(self):
        with self._mode_control_lock, self._stream_condition, self._geometry_state_guard():
            self._station_compute_tick_locked()
            self._station_compute_join_locked()
            return self._station_compute_pending or self._station_compute_retired

    def _station_compute_ticket_code(self, ticket):
        self._station_compute_tick_locked()
        if self._station_compute_retired:
            return 'TARGET_LOST'
        if self._station_compute_pending:
            return CODE
        if self._station_compute_cutoff_ns:
            try:
                snapshot = ticket.payload[0]
                stamps = tuple(getattr(snapshot, 'sample_stamp_ns', ())) or (snapshot.stamp_ns,)
            except (AttributeError, TypeError, IndexError):
                stamps = (round(float(ticket.snapshot_stamp_sec) * 1e9),)
            if any(int(ns) <= self._station_compute_cutoff_ns for ns in stamps):
                return CODE
        return ''

    def _station_compute_status_cb(self, status):
        with self._mode_control_lock, self._stream_condition, self._geometry_state_guard():
            if (status.get('generation') != (self._mode_selection or {}).get('generation')
                    or status.get('selection_stamp_ns') != (self._mode_selection or {}).get('stamp_ns')):
                return
            ns = status.get('source_stamp_ns')
            if type(ns) is not int or ns <= 0:
                return
            reference = self._station_compute_reference
            if (reference is not None and ns < reference['contract']['source_ns']
                    and ns <= self._station_compute_cutoff_ns
                    and status.get('state') == 'processing_deadline_pending'
                    and status.get('target_lost') is False and status.get('first_loss') is None):
                return  # Late old pending cannot withdraw a recovered source.
            self._unknown_identity_cache(self._station_compute_status, ns, deepcopy(status))
            if (reference is not None and ns == reference['contract']['source_ns']
                    and status.get('state') == 'ready'
                    and status.get('station_compute_wait') is not None
                    and status['station_compute_wait'] != reference['contract']):
                self._station_compute_retire('same ready source changed its contract')
                return
            if self._station_compute_reference is not None and status.get('target_lost') is True:
                self._station_compute_retire('producer retired target')
                return
            self._station_compute_tick_locked()
            reference = self._station_compute_reference
            if reference is not None and status.get('state') == 'processing_deadline_pending':
                try:
                    now = int(self._ros_source_clock_ns())
                    if (status.get('target_lost') is not False
                            or status.get('first_loss') is not None
                            or ns > now
                            or reference_binding(status, self._mode_selection)
                               != reference['contract']['binding']['reference_binding']):
                        raise ValueError('processing pending receipt changed its registered identity')
                    validate_recovery_parent(reference['contract'],
                        parent=status.get('station_compute_wait'),
                        chain=status.get('station_compute_recovery_chain'),
                        binding=reference['contract']['binding'], now_ns=now)
                    self._station_compute_quarantine(ns)
                except (ValueError, KeyError, TypeError) as exc:
                    self._station_compute_retire(str(exc))
                    return
            self._station_compute_join_locked()

    def _station_compute_join_locked(self):
        if self._station_compute_retired or not self._station_compute_scope():
            return
        reference = self._station_compute_reference
        for ns in sorted(self._station_compute_status):
            # Original object/mask gates can consume part of a frame budget.
            # Each cached candidate must be assessed with the current clock.
            now = int(self._ros_source_clock_ns())
            status = self._station_compute_status[ns]
            if reference is not None and ns <= reference['contract']['source_ns']:
                continue
            obj = self._station_compute_objects.get(ns)
            mask = self._station_compute_masks.get(ns)
            if obj is None:
                continue
            try:
                if not obj.detected:
                    if reference is None:
                        continue
                    if (status.get('state') != 'processing_deadline_pending'
                            or status.get('target_lost') is not False
                            or status.get('first_loss') is not None):
                        raise ValueError('untyped false object cannot preserve station')
                    validate_recovery_parent(reference['contract'],
                        parent=status.get('station_compute_wait'),
                        chain=status.get('station_compute_recovery_chain'),
                        binding=reference['contract']['binding'], now_ns=now)
                    self._station_compute_quarantine(ns)
                    continue
                if ns <= self._station_compute_cutoff_ns:
                    continue
                if status.get('state') != 'ready' or mask is None:
                    continue
                contract = status.get('station_compute_wait')
                if contract is None:
                    continue
                self._station_compute_context(contract)
                binding = reference_binding(status, self._mode_selection)
                if (binding != contract['binding']['reference_binding']
                        or contract['source_ns'] != ns or not mask[0]
                        or mask[1] != status['color_frame_id']
                        or status.get('station_compute_mask') != mask[3]
                        or obj.header.stamp.to_nsec() != ns
                        or obj.header.frame_id != 'base_link'
                        or obj.label != 'unknown_small'):
                    raise ValueError('station ready does not match actual object/mask/source')
                recovered = self._station_compute_pending
                if reference is not None:
                    if contract['binding'] != reference['contract']['binding']:
                        raise ValueError('station binding changed')
                    if recovered:
                        if status.get('station_compute_recovery') is None:
                            # A normal READY may not have run the additional
                            # recovery proof while its producer reference was
                            # still fresh. It cannot recover OUR older pin.
                            continue
                # Stale cached READY is unusable, not a positive identity
                # contradiction. It cannot shorten or renew the old wait.
                validate_contract(contract, binding=contract['binding'], now_ns=ns)
                if not ns <= now < min(contract['geometry_deadline_ns'], contract['identity_deadline_ns']):
                    continue
                self._station_compute_check_joints(contract['binding'], ns)
                if reference is None:
                    self._station_compute_check_joints(contract['binding'],
                        self._measurement_remote_request['source_stamps_ns'][-1])
                admitted = validate_registration(contract, binding=contract['binding'], now_ns=now)
                if reference is not None:
                    if recovered:
                        validate_recovery_parent(reference['contract'],
                            parent=status['station_compute_recovery'],
                            chain=status.get('station_compute_recovery_chain'),
                            binding=contract['binding'], now_ns=now, source_ns=ns)
                        if time.monotonic() >= reference['identity_monotonic']:
                            raise ValueError('recovery local deadline expired')
                # Run the original mask/object gates on the actual new data.
                # The reference remains pending until both calls and all
                # post-call lifecycle/deadline checks have succeeded.
                super().mask_cb(mask[2])
                super().object_cb(obj)
                self._station_compute_context(contract)
                now = int(self._ros_source_clock_ns())
                if (self._current_stream_target_identity().epoch != contract['binding']['target_epoch']
                        or not getattr(self.latest_object, 'detected', False)
                        or self.latest_object.header.stamp.to_nsec() != ns):
                    raise ValueError('original measured object gate rejected recovery')
                if reference is not None:
                    # A candidate aging during its original measurement gates
                    # cannot renew or destroy a still-live registered identity.
                    # Real owner/feedback/clock/deadline failures remain fatal.
                    self._station_compute_context(reference['contract'])
                    if (now < reference['last_now_ns']
                            or time.monotonic() >= reference['identity_monotonic']):
                        raise ValueError('station_compute_wait_clock_or_deadline')
                    validate_contract(reference['contract'],
                        binding=reference['contract']['binding'], now_ns=now)
                    if recovered:
                        validate_recovery_parent(reference['contract'],
                            parent=status['station_compute_recovery'],
                            chain=status.get('station_compute_recovery_chain'),
                            binding=contract['binding'], now_ns=now)
                if now >= admitted['geometry_deadline_ns']:
                    if reference is not None:
                        self._station_compute_quarantine(ns)
                    continue  # Discard this source; never register its clock.
                validate_registration(admitted, binding=contract['binding'], now_ns=now)
                if recovered:
                    validate_recovery_parent(reference['contract'],
                        parent=status['station_compute_recovery'],
                        chain=status.get('station_compute_recovery_chain'),
                        binding=contract['binding'], now_ns=now, source_ns=ns)
                    if time.monotonic() >= reference['identity_monotonic']:
                        raise ValueError('recovery expired during commit')
                    self._station_compute_cutoff_ns = max(self._station_compute_cutoff_ns, ns - 1)
                    self._direct_near_field_submission_generation = None
                mono = time.monotonic()
                self._station_compute_reference = dict(contract=admitted, last_now_ns=now,
                    object=deepcopy(obj), mask=deepcopy(mask[3]),
                    geometry_monotonic=mono + (admitted['geometry_deadline_ns'] - now) / 1e9,
                    identity_monotonic=mono + (admitted['identity_deadline_ns'] - now) / 1e9)
                self._station_compute_pending = False
                reference = self._station_compute_reference
            except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
                if reference is not None:
                    self._station_compute_retire(str(exc))
                    return
                # Missing/late registration cannot create a new exception.
                continue

    def object_cb(self, msg):
        if (not hasattr(self, '_stream_condition')
                or ((getattr(self, '_measurement_remote_request', None) or {}).get('state') != 'qualified'
                    and self._station_compute_reference is None)):
            return super().object_cb(msg)
        with self._stream_condition, self._geometry_state_guard():
            ns = msg.header.stamp.to_nsec()
            reference = self._station_compute_reference
            if (ns <= self._station_compute_cutoff_ns
                    and (not self._station_compute_pending
                         or (reference is not None and ns < reference['contract']['source_ns']))):
                return
            self._unknown_identity_cache(self._station_compute_objects, ns, deepcopy(msg))
            self._station_compute_tick_locked()
            reference = self._station_compute_reference
            if (reference is not None and ns == reference['contract']['source_ns']
                    and msg.detected and msg != reference['object']):
                self._station_compute_retire('same source changed measured object')
                return
            if self._station_compute_reference is not None and not msg.detected:
                self._station_compute_quarantine(ns)
            if self._station_compute_pending:
                self._station_compute_join_locked()
                return
            result = super().object_cb(msg)
            self._station_compute_join_locked()
            return result

    def mask_cb(self, msg):
        if (not hasattr(self, '_stream_condition')
                or ((getattr(self, '_measurement_remote_request', None) or {}).get('state') != 'qualified'
                    and self._station_compute_reference is None)):
            return super().mask_cb(msg)
        with self._stream_condition, self._geometry_state_guard():
            ns = msg.header.stamp.to_nsec()
            reference = self._station_compute_reference
            if (ns <= self._station_compute_cutoff_ns
                    and (not self._station_compute_pending
                         or (reference is not None and ns < reference['contract']['source_ns']))):
                return
            mask = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            normalized = np.ascontiguousarray(mask != 0, dtype=np.uint8)
            digest = dict(sha256=hashlib.sha256(normalized.tobytes()).hexdigest(),
                shape=list(normalized.shape), frame_id=msg.header.frame_id)
            self._unknown_identity_cache(self._station_compute_masks, msg.header.stamp.to_nsec(),
                (bool(mask.ndim == 2 and np.any(mask)), msg.header.frame_id, deepcopy(msg), digest))
            self._station_compute_tick_locked()
            reference = self._station_compute_reference
            if (reference is not None and msg.header.stamp.to_nsec() == reference['contract']['source_ns']
                    and np.any(mask) and digest != reference['mask']):
                self._station_compute_retire('same source changed measured mask')
                return
            if self._station_compute_pending:
                self._station_compute_join_locked()
                return
            result = super().mask_cb(msg)
            self._station_compute_join_locked()
            return result
