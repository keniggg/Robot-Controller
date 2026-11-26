"""Task-side identity wait; cached geometry never acquires execution authority."""
from copy import deepcopy
import hashlib
import json
import time

import numpy as np
import rospy
from sensor_msgs.msg import Image

from .station_compute_reacquisition import (
    validate_contract, validate_registration, validate_recovery_parent)
from .unknown_pending_identity import reference_binding
from .rgb_observation_source import bracket_feedback, digest
from alicia_flexible_grasp.robot.observation_view_gateway import _camera_configuration_contract
from alicia_flexible_grasp.grasp.grasp_state_machine import GraspStages


PENDING = 'TARGET_PROCESSING_PENDING'


def _ns(value):
    return int(value.to_nsec())


class StationComputeWaitTaskMixin:
    def _reset_station_compute_task(self):
        self._station_task_record = None
        self._station_task_objects = {}
        self._station_task_masks = {}
        self._station_task_statuses = {}
        self._station_task_proven_contracts = {}
        self._station_task_retired = False
        self._station_task_cutoff = 0
        self._station_task_disarmed = None

    def _setup_station_compute_task_io(self):
        topic = rospy.get_param('/perception', {}).get('output_mask_topic', '/perception/object_mask')
        self._station_task_mask_sub = rospy.Subscriber(topic, Image,
            self._station_compute_task_mask_cb, queue_size=16)
        self._station_task_timer = rospy.Timer(rospy.Duration(.05), self._station_compute_task_tick)

    @staticmethod
    def _station_task_cache(cache, ns, value):
        cache[ns] = deepcopy(value)
        while len(cache) > 16:
            del cache[min(cache)]

    def _station_task_owner_key(self):
        session = getattr(self, '_observe_return_session', None) or {}
        lease = getattr(self, '_observation_measurement_request', None) or {}
        return (session.get('session_id'), session.get('view_plan_id'),
                lease.get('lease_id'), getattr(self, '_near_field_phase_id', None))

    def _station_task_receiving(self):
        if getattr(self, '_station_task_record', None) is not None:
            return True
        # Subscriber callbacks must not acquire the action lock during an
        # actual motion, which holds that lock across its synchronous call.
        selection = getattr(self, '_mode_bound_selection', None) or {}
        plan = getattr(self, '_bound_execution_plan', None)
        return (not getattr(self, '_station_task_retired', False)
            and getattr(self, 'active', False)
            and getattr(self, 'stage', None) == GraspStages.PLAN_PREGRASP
            and selection.get('mode') == 'unknown'
            and selection.get('strategy') == 'observe_return'
            and getattr(plan, 'diagnostic', '') == 'FAR_FIELD_OBSERVATION_PLAN'
            and self._station_task_owner_key() != self._station_task_disarmed)

    def _station_task_disarm(self):
        self._station_task_disarmed = self._station_task_owner_key()
        self._station_task_record = None
        self._station_task_objects.clear()
        self._station_task_masks.clear()
        self._station_task_statuses.clear()
        self._station_task_proven_contracts.clear()

    def _station_task_context(self, contract, *, admission=False, source_ns=None):
        b = contract['binding']
        selection = self._mode_bound_selection
        session = getattr(self, '_observe_return_session', None) or {}
        lease = getattr(self, '_observation_measurement_request', None) or {}
        phase = getattr(self, '_published_near_field_phase', None)
        plan = getattr(self, '_bound_execution_plan', None)
        if (self._station_task_retired or not self._selection_current(selection)
                or selection != b['selection'] or not getattr(self, 'active', False)
                or getattr(self, '_execution_authority_revoked', False)
                or rospy.get_param('/gui/joint_direct_mode', False) is not False
                or session.get('version') != 2 or session.get('phase') != 'observing'
                or lease.get('state') != 'qualified' or lease.get('motion_kind') != 'observation'
                or lease.get('lease_id') != b['lease_id']
                or any(session.get(k) != b[k] or lease.get(k) != b[k] for k in (
                    'selection', 'session_id', 'view_plan_id', 'view_index', 'target_epoch', 'target_track_id'))
                or int(session['deadline_ns']) != contract['session_deadline_ns']
                or plan is None or plan.diagnostic != 'FAR_FIELD_OBSERVATION_PLAN'
                or plan.model_choice != 'unknown_tabletop' or plan.plan_id != b['view_plan_id']
                or plan.target_track_id != b['target_track_id']
                or phase is None or phase.active is not True
                or not getattr(self, '_near_field_active', False)
                or phase.planning_stage != 'contact_replan' or phase.phase_id != b['phase_id']
                or self._near_field_phase_id != b['phase_id']
                or _ns(phase.header.stamp) != b['phase_started_ns']
                or _ns(phase.reference_source_stamp) != b['phase_reference_source_ns']
                or phase.reference_target_track_id != b['target_track_id']
                or phase.reference_center_valid is not True
                or _ns(phase.deadline) != contract['phase_deadline_ns']
                or self._near_field_phase_deadline_sec != phase.deadline.to_sec()):
            raise ValueError('station_task_owner_changed')
        # PLAN_PREGRASP is an idle planning wait even while the task's active
        # flag remains true. A frozen CONTACT plan is never in this scope.
        if admission and self.stage != GraspStages.PLAN_PREGRASP:
            raise ValueError('station_task_not_planning')
        if digest(_camera_configuration_contract(rospy.get_param('/camera'))) != b['camera_configuration_sha256']:
            raise ValueError('station_task_camera_changed')
        with self._following_evidence_lock:
            epoch = self._following_epoch_ns
            messages = tuple(self._following_accepted_history)
        if epoch != b['control_epoch_ns'] or lease.get('control_epoch_ns') != epoch:
            raise ValueError('station_task_control_epoch_changed')
        rows = []
        for msg in messages:
            if msg.header.frame_id != 'sdk_measured':
                continue
            names = [name.lower() for name in msg.name]
            if len(names) != len(set(names)) or len(names) != len(msg.position):
                raise ValueError('station_task_invalid_feedback')
            positions = dict(zip(names, msg.position))
            q = np.asarray([positions['joint%d' % i] for i in range(1, 7)], dtype=float)
            if not np.isfinite(q).all():
                raise ValueError('station_task_invalid_feedback')
            rows.append((_ns(msg.header.stamp), q))
        current = rospy.Time.now().to_nsec()
        if not rows or not 0 <= current-max(ns for ns, _ in rows) < 800_000_000:
            raise ValueError('station_task_feedback_stale')
        q_station = np.asarray(b['station_q_rad'])
        since = int(lease['source_stamps_ns'][-1])
        measured = [q for ns, q in rows if ns >= since]
        if not measured or any(np.max(np.abs(q-q_station)) > .004 for q in measured):
            raise ValueError('station_task_pose_changed')
        if source_ns is not None:
            q, before, after = bracket_feedback(rows, source_ns, epoch)
            if any(np.max(np.abs(np.asarray(v)-q_station)) > .004 for v in (q, before[1], after[1])):
                raise ValueError('station_task_source_pose_changed')

    def _station_task_retire(self, reason):
        self._station_task_retired = True
        self._station_task_record = None
        selected = deepcopy(self._mode_bound_selection)
        with self._unknown_support_lock:
            if self._unknown_target_loss is None:
                self._unknown_target_loss = dict(selection=selected, reason='TARGET_LOST: '+str(reason))
        self._clear_grasp6d_authority()

    def _station_task_quarantine(self):
        record = self._station_task_record
        if record is None:
            return
        record['pending'] = True
        self._station_task_cutoff = max(self._station_task_cutoff, record['contract']['source_ns'])
        self.latest_obj = self.latest_obj_time = None
        self.latest_visual_obj = self.latest_visual_obj_time = None
        self.latest_target_geometry = None
        preview = getattr(self, 'latest_grasp6d_preview_plan', None)
        if preview is not None and getattr(preview, 'diagnostic', '') == 'CONTACT_EXECUTION_PLAN':
            self.latest_grasp6d_preview_plan = None
        # Do not tombstone/revoke the old FAR_FIELD plan: it is still needed
        # for the session's metadata rebind, never for an old physical action.

    def _station_compute_task_geometry(self, msg):
        """Quarantine a bound pending notification without retiring identity.

        Plain reason strings cannot authorize this exception. The task must
        already own a live, three-topic-registered station, and the notification
        must identify that exact contract or a proven same-station successor.
        No incoming geometry, historical plan, or renewed deadline is admitted.
        """
        if (getattr(msg, 'valid', None) is not False
                or str(getattr(msg, 'failure_reason', '')).partition(':')[0] != PENDING
                or getattr(self, '_station_task_record', None) is None):
            return False
        with self._grasp6d_plan_guard():
            self._station_task_check()
            record = self._station_task_record
            if record is None:
                return False
            try:
                contract = record['contract']
                self._station_task_context(contract, admission=True)
                now = rospy.Time.now().to_nsec()
                ns = _ns(msg.header.stamp)
                if (not contract['binding']['phase_started_ns'] <= ns <= now
                        or msg.header.frame_id != self._published_near_field_phase.header.frame_id
                        or msg.target_track_id != contract['binding']['target_track_id']):
                    return False
                payload = json.loads(msg.failure_reason.partition(':')[2])
                if (not isinstance(payload, dict) or set(payload) != {
                        'station_compute_wait', 'station_compute_recovery_chain'}):
                    return False
                offered = payload['station_compute_wait']
                if offered['source_ns'] < contract['source_ns']:
                    # A recovered source supersedes only a contract that this
                    # task registered or validated as a recovery ancestor; do
                    # not infer ownership from a
                    # matching reason, binding, or arbitrary historical stamp.
                    return (offered == self._station_task_proven_contracts.get(offered['source_ns'])
                        and offered['binding'] == contract['binding'])
                if ns < offered['source_ns']:
                    return False
                validate_recovery_parent(contract, parent=offered,
                    chain=payload['station_compute_recovery_chain'],
                    binding=contract['binding'], now_ns=now)
                self._station_task_quarantine()
                return True
            except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
                return False

    def _station_task_check(self):
        record = self._station_task_record
        if record is None:
            return False
        try:
            contract = record['contract']
            self._station_task_context(contract)
            state = validate_contract(contract, binding=contract['binding'], now_ns=rospy.Time.now().to_nsec())
            mono = time.monotonic()
            if mono >= record['identity_mono']:
                raise ValueError('station_task_identity_expired')
            if state == 'PENDING' or mono >= record['geometry_mono']:
                self._station_task_quarantine()
            return record['pending']
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
            self._station_task_retire(str(exc))
            return False

    def _station_compute_task_tick(self, _event=None):
        if not self._station_task_receiving():
            return
        with self._grasp6d_plan_guard():
            self._station_task_check()
            self._station_task_join()

    def _station_task_join(self):
        if not self._station_task_receiving():
            return
        now = rospy.Time.now().to_nsec()
        for ns in sorted(self._station_task_statuses):
            record = self._station_task_record
            if record is not None and ns <= record['contract']['source_ns']:
                continue
            status = self._station_task_statuses[ns]
            obj = self._station_task_objects.get(ns)
            mask = self._station_task_masks.get(ns)
            if status.get('state') != 'ready' or obj is None or mask is None or obj.detected is not True:
                continue
            try:
                proven_ancestors = ()
                contract = status['station_compute_wait']
                if contract['source_ns'] != ns or reference_binding(status, self._mode_bound_selection) != contract['binding']['reference_binding']:
                    raise ValueError('station_task_source_binding_changed')
                self._station_task_context(contract, admission=True, source_ns=ns)
                registered = validate_registration(contract, binding=contract['binding'], now_ns=now)
                if obj.label != 'unknown_small' or obj.header.frame_id != self._published_near_field_phase.header.frame_id:
                    raise ValueError('station_task_object_changed')
                if not self._observed_target_matches_plan(self._bound_execution_plan, obj, rospy.get_param('/grasp', {})):
                    raise ValueError('station_task_target_changed')
                if status['station_compute_mask'] != mask or mask['frame_id'] != status['color_frame_id']:
                    raise ValueError('station_task_mask_changed')
                if record is not None:
                    old = record['contract']
                    if old['binding'] != contract['binding']:
                        raise ValueError('station_task_reference_changed')
                    if record['pending']:
                        validate_recovery_parent(old, parent=status.get('station_compute_recovery'),
                            chain=status.get('station_compute_recovery_chain'),
                            binding=old['binding'], now_ns=now, source_ns=ns)
                        if time.monotonic() >= record['identity_mono']:
                            raise ValueError('station_task_identity_expired')
                        self._station_task_cutoff = max(self._station_task_cutoff, ns-1)
                super().obj_cb(obj)
                if getattr(self, 'latest_obj', None) is None:
                    raise ValueError('station_task_original_object_gate_rejected')
                now = rospy.Time.now().to_nsec()
                registered = validate_registration(contract, binding=contract['binding'], now_ns=now)
                if record is not None and record['pending']:
                    validate_recovery_parent(record['contract'],
                        parent=status.get('station_compute_recovery'),
                        chain=status.get('station_compute_recovery_chain'),
                        binding=record['contract']['binding'], now_ns=now, source_ns=ns)
                    if time.monotonic() >= record['identity_mono']:
                        raise ValueError('station_task_identity_expired')
                    proven_ancestors = (status.get('station_compute_recovery_chain')
                        or (status['station_compute_recovery'],))
                if (record is not None and not record['pending']
                        and status.get('station_compute_recovery') is not None):
                    # Optional ancestry is evidence for delayed invalidations,
                    # never an extra condition on an ordinary fresh READY.
                    try:
                        validate_recovery_parent(record['contract'],
                            parent=status['station_compute_recovery'],
                            chain=status.get('station_compute_recovery_chain'),
                            binding=record['contract']['binding'], now_ns=now, source_ns=ns)
                        proven_ancestors = (status.get('station_compute_recovery_chain')
                            or (status['station_compute_recovery'],))
                    except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
                        pass
                mono = time.monotonic()
                # Registration is source-clock based; repeat receipts never
                # change these monotonic deadlines or refresh old geometry.
                self._station_task_record = dict(contract=registered, pending=False,
                    object=deepcopy(obj), mask=deepcopy(mask),
                    geometry_mono=mono+(registered['geometry_deadline_ns']-now)/1e9,
                    identity_mono=mono+(registered['identity_deadline_ns']-now)/1e9)
                for ancestor in proven_ancestors:
                    self._station_task_cache(self._station_task_proven_contracts,
                        ancestor['source_ns'], ancestor)
                self._station_task_cache(self._station_task_proven_contracts, ns, registered)
            except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
                # Missing/late or unordered inputs cannot manufacture a new
                # wait. Existing pending ownership expires on its fixed clock.
                continue

    def _station_compute_task_status(self, status):
        if not self._station_task_receiving():
            return
        if self._station_task_record is None and not isinstance(status.get('station_compute_wait'), dict):
            return
        with self._grasp6d_plan_guard():
            if self._station_task_record is None and not isinstance(status.get('station_compute_wait'), dict):
                return
            self._station_task_check()
            record = self._station_task_record
            ns = status.get('source_stamp_ns')
            if type(ns) is not int or not 0 < ns <= rospy.Time.now().to_nsec():
                return
            selected = self._mode_bound_selection or self._mode_selection or {}
            if (status.get('mode') != 'unknown' or status.get('generation') != selected.get('generation')
                    or status.get('selection_stamp_ns') != selected.get('stamp_ns')
                    or ns <= selected.get('stamp_ns', 0)):
                return
            if status.get('target_lost') is True:
                if record is not None:
                    self._station_task_retire('producer reported target lost')
                return
            if (record is not None and ns < record['contract']['source_ns']
                    and ns <= self._station_task_cutoff):
                return
            offered = status.get('station_compute_wait')
            if (record is not None and ns == record['contract']['source_ns']
                    and isinstance(offered, dict) and offered != record['contract']):
                # Same-source metadata cannot rewrite a registered contract.
                # A bridged pending envelope may name a strictly later READY.
                if not (status.get('state') == 'processing_deadline_pending'
                        and offered.get('source_ns', 0) > ns):
                    self._station_task_retire('same-source station contract changed')
                    return
            self._station_task_cache(self._station_task_statuses, ns, status)
            if (record is not None and ns > record['contract']['source_ns']
                    and isinstance(offered, dict) and isinstance(offered.get('binding'), dict)
                    and offered['binding'] != record['contract']['binding']):
                self._station_task_retire('producer station binding changed')
                return
            if record is not None and status.get('state') != 'ready':
                if (status.get('state') == 'processing_deadline_pending'
                        and status.get('target_lost') is False):
                    try:
                        validate_recovery_parent(record['contract'],
                            parent=status.get('station_compute_wait'),
                            chain=status.get('station_compute_recovery_chain'),
                            binding=record['contract']['binding'], now_ns=rospy.Time.now().to_nsec())
                        self._station_task_quarantine()
                    except (ValueError, KeyError, TypeError, AttributeError):
                        self._station_task_retire('station pending contract changed')
                elif ns > record['contract']['source_ns']:
                    self._station_task_retire('unqualified producer failure during station wait')
            self._station_task_join()

    def _station_compute_task_object(self, msg):
        if not self._station_task_receiving():
            return False
        with self._grasp6d_plan_guard():
            self._station_task_check()
            ns = _ns(msg.header.stamp)
            if ns <= 0 or ns > rospy.Time.now().to_nsec():
                return False
            record = self._station_task_record
            if (record is not None and ns < record['contract']['source_ns']
                    and ns <= self._station_task_cutoff):
                return True
            if (record is not None and ns == record['contract']['source_ns']
                    and msg.detected is True and msg != record['object']):
                self._station_task_retire('same-source station object changed')
                return True
            self._station_task_cache(self._station_task_objects, ns, msg)
            if record is not None and msg.detected is not True:
                self._station_task_quarantine()
                known = self._station_task_statuses.get(ns)
                if known is not None:
                    self._station_compute_task_status(known)
                return True
            pending = bool(record is not None and record['pending'])
            self._station_task_join()
            return pending or self._station_task_retired

    def _station_compute_task_mask_cb(self, msg):
        if not self._station_task_receiving():
            return
        try:
            if msg.encoding != 'mono8' or msg.width <= 0 or msg.height <= 0 or msg.step < msg.width:
                return
            raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
            pixels = (raw.reshape(msg.height, msg.step)[:, :msg.width] > 0).astype(np.uint8)
            mask = dict(sha256=hashlib.sha256(pixels.tobytes()).hexdigest(),
                        shape=[msg.height, msg.width], frame_id=msg.header.frame_id)
            if not pixels.any():
                return
            with self._grasp6d_plan_guard():
                self._station_task_check()
                record = self._station_task_record
                if (record is not None and _ns(msg.header.stamp) == record['contract']['source_ns']
                        and mask != record['mask']):
                    self._station_task_retire('same-source station mask changed')
                    return
                self._station_task_cache(self._station_task_masks, _ns(msg.header.stamp), mask)
                self._station_task_join()
        except (ValueError, TypeError, AttributeError):
            return

    def _station_task_plan_failure(self, plan):
        pending = self._station_task_check()
        if self._station_task_retired:
            return self._station_task_result(False, 'TARGET_LOST', 'station wait was permanently retired')
        if pending:
            return self._station_task_result(False, PENDING, 'waiting for a new independently measured frame')
        if (self._station_task_cutoff > 0
                and getattr(plan, 'diagnostic', '') == 'CONTACT_EXECUTION_PLAN'
                and _ns(plan.header.stamp) <= self._station_task_cutoff):
            return self._station_task_result(False, PENDING, 'contact source predates measured recovery')
        return None

    def _copy_near_field_preview_candidate(self, current_plan, *args, **kwargs):
        with self._grasp6d_plan_guard():
            fault = self._station_task_plan_failure(current_plan)
            if fault is not None:
                return fault, None
            preview = getattr(self, 'latest_grasp6d_preview_plan', None)
            if (self._station_task_record is not None and preview is not None
                    and not getattr(preview, 'valid', False)
                    and getattr(preview, 'candidate_source', '') == 'near_field_pending'
                    and str(getattr(preview, 'diagnostic', '')).partition(':')[0] == PENDING):
                # A late preview can outlive the old pending interval. It is
                # a waiting hint, never permission to re-pend a fresh record.
                return self._station_task_result(False, PENDING, 'waiting for measured station recovery'), None
            result, candidate = super()._copy_near_field_preview_candidate(current_plan, *args, **kwargs)
            if result.ok:
                fault = self._station_task_plan_failure(candidate)
                if fault is not None:
                    return fault, None
            return result, candidate

    def _before_near_field_terminal_recovery(self, *args, **kwargs):
        with self._grasp6d_plan_guard():
            if self._station_task_check():
                return dict(waiting=True)
        return super()._before_near_field_terminal_recovery(*args, **kwargs)

    def _before_near_field_contact_freeze(self, candidate, current_plan, gcfg):
        with self._grasp6d_plan_guard():
            fault = self._station_task_plan_failure(candidate)
            if fault is not None:
                return dict(retry=True, minimum_stamp_ns=max(1, self._station_task_cutoff+1),
                            phase_deadline_sec=self._near_field_phase_deadline_sec)
        return super()._before_near_field_contact_freeze(candidate, current_plan, gcfg)

    def _freeze_execution_plan(self, plan, *args, **kwargs):
        with self._grasp6d_plan_guard():
            fault = self._station_task_plan_failure(plan)
            if fault is not None:
                raise ValueError(fault.code+': '+fault.reason)
            result = super()._freeze_execution_plan(plan, *args, **kwargs)
            self._station_task_disarm()
            return result

    def _observe_return_publish(self, message):
        session = getattr(self, '_observe_return_session', None) or {}
        if (self._station_task_record is not None and message.get('version') == 2
                and message.get('phase') == 'observing'
                and message.get('session_id') == session.get('session_id')
                and message.get('view_index') == session.get('view_index', 0) + 1):
            # The caller has verified the supplemental report and transition.
            # Stop the old station's clock before the asynchronous ACK/admit
            # wait. This is only metadata handoff; original new-plan action
            # validation and measured movement gates still follow it.
            with self._grasp6d_plan_guard():
                plan = self._bound_execution_plan
                fault = self._station_task_plan_failure(plan)
                if fault is None:
                    fault = self._validate_bound_plan_locked(plan, rospy.get_param('/grasp', {}))
                if not fault.ok:
                    raise ValueError(fault.code + ': ' + fault.reason)
                self._station_task_disarm()
        return super()._observe_return_publish(message)

    def _invoke_plan_bound_action(self, plan, gcfg, stage_label, action):
        with self._grasp6d_plan_guard():
            historical = stage_label == 'supplemental observation rebind'
            fault = self._station_task_plan_failure(plan)
            if fault is not None:
                return fault, None
            if (self._station_task_record is not None and not historical
                    and getattr(plan, 'diagnostic', '') == 'FAR_FIELD_OBSERVATION_PLAN'):
                return self._station_task_result(False, PENDING,
                    'old observation is historical while waiting for contact'), None
            return super()._invoke_plan_bound_action(plan, gcfg, stage_label, action)
