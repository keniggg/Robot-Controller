"""Prepare an isolated GEN42 candidate; never modify the running source tree."""
from pathlib import Path
import ast
import hashlib
import json

HERE = Path(__file__).resolve().parent
WORK = HERE.parents[1]
SOURCE = WORK / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
TARGET = HERE / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
original = SOURCE.read_text()
text = original

old = '''        with stream_guard, self._geometry_state_guard():
            lifecycle = self._multiview_lifecycle_token()
            self._latest_fused_scene_audit = None
            self._latest_box_registration_choice = None
        try:
            target_depth, object_mask = self._snapshot_geometry_inputs(snapshot)
'''
new = '''        with stream_guard, self._geometry_state_guard():
            # Some direct API callers have not prepared geometry before.
            # Initialize absent fields without clearing a newer cache writer.
            self.__dict__.setdefault('_latest_fused_scene_audit', None)
            self.__dict__.setdefault('_latest_box_registration_choice', None)
            preparation = self._capture_geometry_preparation()
            lifecycle = preparation['lifecycle']
        try:
            target_depth, object_mask = self._snapshot_geometry_inputs(snapshot)
'''
assert text.count(old) == 1
text = text.replace(old, new, 1)

start = text.index('            with stream_guard, self._geometry_state_guard():\n',
                   text.index('            registration_box = (self._raw_box_registration_model('))
end = text.index('        if fused_replay is not None:\n', start)
text = text[:start] + '''            # Estimation/qualification may overlap a real lifecycle change.
            # Reject a known stale owner before any historical ICP/enclosure.
            with stream_guard, self._geometry_state_guard():
                if not self._geometry_preparation_current(preparation):
                    return self._geometry_preparation_stale_result(
                        preparation, snapshot.source_mode, target_depth, transform)
            raw_source = dict(snapshot=snapshot, geometry=estimate,
                intrinsics=deepcopy(intrinsics), transform=np.frombuffer(
                    np.asarray(transform, dtype=float).tobytes(), dtype=float).reshape(4, 4),
                observation=observation, lifecycle=lifecycle)
            scene_audit = None
            registration_choice = None
            if preparation['uses_history']:
                # Surface values are immutable. Registration, all-point
                # enclosure, coordinate conversion and provenance freezing
                # must allow fresh station input callbacks to make progress.
                registration, fused, registration_choice, evidence = (
                    self._compute_near_field_registration(
                        preparation['surface'], preparation['reference'], observation,
                        raw_geometry=estimate, raw_box_model=registration_box,
                        config=preparation['registration_config'],
                        voxel_size_m=preparation['voxel_size_m'], lifecycle=lifecycle))
                with stream_guard, self._geometry_state_guard():
                    if not self._geometry_preparation_current(preparation):
                        return self._geometry_preparation_stale_result(
                            preparation, snapshot.source_mode, target_depth, transform)
                surface, snapshot_reference = self._snapshot_surface_values(
                    fused, preparation['reference'], observation, evidence)
                if surface is not None and len(surface.view_stamps_ns) >= 2:
                    try:
                        estimate, scene_audit = enclose_registered_surface(
                            estimate, surface, expected_identity=observation.identity,
                            max_size_m=preparation['max_size_m'],
                            max_height_m=preparation['max_height_m'])
                        scene_audit = dict(scene_audit,
                            snapshot_stamp_ns=int(observation.stamp_ns),
                            coordinate_frame='current_snapshot_base_estimate',
                            geometry_consumers='candidate_contact_analytic_sweep_moveit_mujoco')
                        if registration_choice is not None:
                            scene_audit['registration_choice'] = deepcopy(registration_choice['audit'])
                        audit_owner = scene_audit
                        try:
                            correction = (np.asarray(evidence.result.transform_base)
                                if isinstance(evidence, RegistrationEvidence) else np.eye(4))
                            binding = dict(generation=lifecycle[0], phase_id=lifecycle[1],
                                source_stamp_ns=int(observation.stamp_ns),
                                target_epoch=observation.identity.epoch,
                                target_track_id=observation.identity.track_id,
                                session_id=preparation['session_id'],
                                surface_reference_coordinates='each_object_coordinate_frame',
                                object_points_sha256=scene_audit['enclosed_points_sha256'])
                            captured = dict(snapshot=surface_data(surface, snapshot_reference,
                                snapshot_stamp_ns=observation.stamp_ns,
                                coordinate_frame='current_snapshot_base_estimate',
                                snapshot_to_reference=correction, request_binding=binding),
                                reference=surface_data(fused, preparation['reference'],
                                snapshot_stamp_ns=observation.stamp_ns,
                                coordinate_frame='phase_reference_base_estimate',
                                snapshot_to_reference=correction, request_binding=binding))
                            if registration_choice is not None:
                                captured['before_registration_reference'] = surface_data(
                                    registration_choice['before_surface'], registration_choice['before_reference'],
                                    snapshot_stamp_ns=observation.stamp_ns,
                                    coordinate_frame='preappend_phase_reference_base_estimate',
                                    snapshot_to_reference=correction,
                                    request_binding=dict(binding,
                                        surface_stage='before_current_registration',
                                        current_source_not_appended=True))
                            fused_replay = (audit_owner, lifecycle, captured, None)
                        except Exception as exc:
                            fused_replay = (audit_owner, lifecycle, None,
                                '%s: %s' % (type(exc).__name__, exc))
                    except (TypeError, ValueError, OverflowError) as exc:
                        # Registration already completed successfully. Keep
                        # that exact source's coherent measured intermediate
                        # result even when the full envelope exceeds a bound.
                        # No scene audit or valid planning geometry is granted.
                        with stream_guard, self._geometry_state_guard():
                            if not self._commit_geometry_preparation_locked(
                                    preparation, observation, raw_source,
                                    scene_audit=None, registration_choice=registration_choice,
                                    registration=registration, fused=fused, evidence=evidence):
                                return self._geometry_preparation_stale_result(
                                    preparation, snapshot.source_mode, target_depth, transform)
                        if registration is not None:
                            self._report_registration_diagnostic(
                                registration, observation, preparation['registration_config'])
                        return (self._invalid_geometry_estimate(
                            'FUSED_SCENE_GEOMETRY_INVALID', str(exc), snapshot.source_mode),
                            target_depth, transform)
            with stream_guard, self._geometry_state_guard():
                if not self._commit_geometry_preparation_locked(
                        preparation, observation, raw_source,
                        scene_audit=scene_audit, registration_choice=registration_choice,
                        registration=(registration if preparation['uses_history'] else None),
                        fused=(fused if preparation['uses_history'] else None),
                        evidence=(evidence if preparation['uses_history'] else None)):
                    return self._geometry_preparation_stale_result(
                        preparation, snapshot.source_mode, target_depth, transform)
                if not preparation['uses_history'] and lifecycle[2]:
                    # Keep the existing subclass dispatch for current-view
                    # seeding (direct/observe_return initial-contact). This
                    # branch performs no historical ICP or fused enclosure.
                    if registration_box is None:
                        self._register_near_field_surface(observation)
                    else:
                        self._register_near_field_surface(observation,
                            raw_geometry=raw_source['geometry'], raw_box_model=registration_box)
            if preparation['uses_history'] and registration is not None:
                self._report_registration_diagnostic(
                    registration, observation, preparation['registration_config'])
''' + text[end:]

start = text.index('    def _snapshot_multiview_surface(self):\n')
end = text.index('    @staticmethod\n    def _registration_rotation_deg', start)
text = text[:start] + '''    def _capture_geometry_preparation(self):
        """Capture immutable inputs while the caller owns geometry state."""
        surface, reference = self._active_multiview_surface()
        return dict(lifecycle=self._multiview_lifecycle_token(),
            invalidation_generation=int(getattr(self, '_geometry_invalidation_generation', 0)),
            surface_owner=getattr(self, '_near_field_fused_surface', None),
            reference_owner=getattr(self, '_near_field_reference_view', None),
            observation_owner=getattr(self, '_latest_target_observation', None),
            raw_owner=getattr(self, '_latest_raw_geometry_source', None),
            registration_owner=getattr(self, '_latest_registration_evidence', None),
            choice_owner=getattr(self, '_latest_box_registration_choice', None),
            surface=surface, reference=reference,
            uses_history=bool(getattr(self, 'near_field_planning_active', False)
                and self._snapshot_registration_uses_history()),
            registration_config=getattr(self, 'multiview_registration_config', RegistrationConfig()),
            voxel_size_m=float(getattr(self, 'geometry_voxel_size_m', .0025)),
            max_size_m=float(getattr(self, 'geometry_max_size_m', .600)),
            max_height_m=float(getattr(self, 'geometry_max_height_m', .500)),
            session_id=str((getattr(self, '_observe_return_session', None) or {}).get('session_id', '')))

    def _geometry_preparation_current(self, captured):
        """Same-generation source changes also revoke an older cache writer."""
        return (captured['lifecycle'] == self._multiview_lifecycle_token()
            and captured['invalidation_generation'] == int(getattr(
                self, '_geometry_invalidation_generation', 0))
            and captured['surface_owner'] is getattr(self, '_near_field_fused_surface', None)
            and captured['reference_owner'] is getattr(self, '_near_field_reference_view', None)
            and captured['observation_owner'] is getattr(self, '_latest_target_observation', None)
            and captured['raw_owner'] is getattr(self, '_latest_raw_geometry_source', None)
            and captured['registration_owner'] is getattr(self, '_latest_registration_evidence', None)
            and captured['choice_owner'] is getattr(self, '_latest_box_registration_choice', None))

    def _geometry_preparation_stale_result(self, captured, source_mode, target_depth, transform):
        """Keep the old lifecycle-error API; same-owner races use local retry."""
        if captured['lifecycle'] != self._multiview_lifecycle_token():
            return (self._invalid_geometry_estimate(
                'TARGET_GEOMETRY_GENERATION_STALE',
                'planning phase, generation or target changed during geometry preparation',
                source_mode), target_depth, transform)
        self._cancel_geometry_preparation(captured)

    def _commit_geometry_preparation_locked(self, captured, observation, raw_source, *,
            scene_audit, registration_choice, registration=None, fused=None, evidence=None):
        """Commit one coherent source; caller owns stream and geometry locks."""
        if not self._geometry_preparation_current(captured):
            return False
        self._latest_target_observation = observation
        self._latest_raw_geometry_source = raw_source
        self._latest_fused_scene_audit = scene_audit
        self._latest_box_registration_choice = registration_choice
        if captured['uses_history']:
            if registration is not None and registration.ok:
                self._near_field_fused_surface = fused
            self._latest_registration_evidence = evidence
        return True

    def _cancel_geometry_preparation(self, captured):
        """Fail closed on owner races; actual lifecycle revocations stay hard."""
        if captured['lifecycle'] != self._multiview_lifecycle_token():
            raise StreamResultCancelled('GENERATION_STALE')
        if captured['invalidation_generation'] != int(getattr(
                self, '_geometry_invalidation_generation', 0)):
            raise StreamResultCancelled(str(getattr(
                self, '_last_geometry_invalidation_code', '') or 'PLAN_STALE'))
        raise StreamResultCancelled('TARGET_PROCESSING_PENDING')

    @staticmethod
    def _snapshot_surface_values(surface, reference, observation, evidence):
        """Transform one captured immutable surface, without reading live state."""
        if (surface is None or reference is None
                or not isinstance(observation, TargetObservation)
                or observation.identity != surface.identity):
            return None, None
        if evidence is None and observation.stamp_ns == reference.stamp_ns:
            return surface, reference
        if (not isinstance(evidence, RegistrationEvidence)
                or evidence.identity != observation.identity
                or evidence.stamp_ns != observation.stamp_ns
                or evidence.result.ok is not True):
            return None, None
        correction = _readonly_rigid_transform(
            evidence.result.transform_base, 'snapshot-to-reference registration')
        inverse = np.linalg.inv(correction)
        def points_in_snapshot(points):
            return np.asarray(points).dot(inverse[:3, :3].T) + inverse[:3, 3]
        return (
            replace(surface, points_base=points_in_snapshot(surface.points_base)),
            replace(reference, points_base=points_in_snapshot(reference.points_base),
                support_normal_base=correction[:3, :3].T.dot(reference.support_normal_base),
                support_offset_m=float(reference.support_offset_m + np.dot(
                    reference.support_normal_base, correction[:3, 3]))),
        )

    def _snapshot_multiview_surface(self):
        """Return captured registered measurements in the current snapshot frame."""
        with self._geometry_state_guard():
            surface, reference = self._active_multiview_surface()
            observation = getattr(self, '_latest_target_observation', None)
            evidence = getattr(self, '_latest_registration_evidence', None)
        return self._snapshot_surface_values(surface, reference, observation, evidence)

    @staticmethod
    def _compute_near_field_registration(surface, reference, observation, *,
            raw_geometry=None, raw_box_model=None, config, voxel_size_m, lifecycle):
        """Run unchanged registration and evidence construction on frozen values."""
        if not isinstance(observation, TargetObservation):
            raise ValueError('observation must be a TargetObservation')
        if surface is None:
            return None, surface, None, None
        moving = surface_view_from_observation(observation)
        choice = None
        if raw_box_model is None:
            result, fused = append_registered_view(
                surface, reference, moving, config=config, voxel_size_m=voxel_size_m)
        else:
            result, fused, audit = append_box_consistent_registered_view(
                surface, reference, moving, raw_geometry, raw_box_model,
                config=config, voxel_size_m=voxel_size_m)
            choice = dict(lifecycle=lifecycle, observation=observation,
                audit=audit, before_surface=surface, before_reference=reference)
        evidence = RegistrationEvidence(identity=observation.identity,
            stamp_ns=observation.stamp_ns, result=result, source_clipped=bool(moving.is_clipped))
        return result, fused, choice, evidence

    @staticmethod
    def _report_registration_diagnostic(result, observation, config):
        diagnostic = support_offset_diagnostic(
            result.support_plane_separation_m, config.maximum_support_offset_delta_m)
        if diagnostic['warning_flag']:
            rospy.logwarn_throttle(
                1.0,
                'SUPPORT_OFFSET_DIAGNOSTIC_REQUIRED: source_stamp_ns=%d '
                'measured_m=%.6f warning_threshold_m=%.6f hard_limit_m=%.6f '
                'registration_ok=%s code=%s',
                observation.stamp_ns, diagnostic['measured_m'],
                diagnostic['warning_threshold_m'], diagnostic['hard_limit_m'],
                result.ok, result.code)

    def _register_near_field_surface(self, observation, *, raw_geometry=None,
                                   raw_box_model=None):
        """Register frozen inputs; abandon a result if its cache owners changed.

        Callers that already hold geometry/stream locks retain their original
        outer lock span. The preparation pipeline calls the pure helper above
        directly so heavy contact computation owns neither lock.
        """
        if not isinstance(observation, TargetObservation):
            raise ValueError('observation must be a TargetObservation')
        with self._geometry_state_guard():
            captured = self._capture_geometry_preparation()
        result, fused, choice, evidence = self._compute_near_field_registration(
            captured['surface'], captured['reference'], observation,
            raw_geometry=raw_geometry, raw_box_model=raw_box_model,
            config=captured['registration_config'], voxel_size_m=captured['voxel_size_m'],
            lifecycle=captured['lifecycle'])
        with self._geometry_state_guard():
            if not self._geometry_preparation_current(captured):
                return None
            self._latest_box_registration_choice = choice
            if result is not None and result.ok:
                self._near_field_fused_surface = fused
            self._latest_registration_evidence = evidence
        if result is not None:
            self._report_registration_diagnostic(result, observation, captured['registration_config'])
        return result

''' + text[end:]

start = text.index('    def _prepare_regular_box_snapshot(self, snapshot, geometry, transform):\n')
end = text.index('    def _inferred_contact_current_tool_audit(self):\n', start)
text = text[:start] + '''    def _prepare_regular_box_snapshot(self, snapshot, geometry, transform):
        """Qualify and enclose immutable pixels before a short owner CAS."""
        with self._geometry_state_guard():
            captured = self._capture_geometry_preparation()
            previous_box = getattr(self, '_regular_box_snapshot', None)
            observation = captured['observation_owner']
            lifecycle = captured['lifecycle']
            if not lifecycle[2]:
                self._regular_box_snapshot = None
                return geometry
            if (not isinstance(observation, TargetObservation)
                    or observation.stamp_ns != self._snapshot_ros_stamp(snapshot).to_nsec()):
                # The snapshot lost its current source owner. Keep any newer
                # box cache intact and stop before candidate generation.
                self._cancel_geometry_preparation(captured)
        # Read the strict live policy exactly once, without geometry locks.
        # A failed policy read revokes this captured box, but never a newer
        # writer's cache. Preserve its original hard configuration exception.
        try:
            requires_measured = self._box_requires_measured_bilateral_contact()
        except Exception:
            with self._geometry_state_guard():
                if (self._geometry_preparation_current(captured)
                        and previous_box is getattr(self, '_regular_box_snapshot', None)):
                    self._regular_box_snapshot = None
            raise
        if requires_measured:
            with self._geometry_state_guard():
                if (not self._geometry_preparation_current(captured)
                        or previous_box is not getattr(self, '_regular_box_snapshot', None)):
                    self._cancel_geometry_preparation(captured)
                self._regular_box_snapshot = None
            return geometry
        intrinsics = self._camera_intrinsics()
        qualified = qualify_regular_box_snapshot(snapshot, intrinsics,
            float(intrinsics.depth_scale), transform, geometry,
            observation.identity, observation.stamp_ns)
        current_tool = self._inferred_contact_current_tool_audit() if qualified.ok else None
        planning, enclosure = (enclose_inferred_box_geometry(geometry, qualified.model)
                               if qualified.ok else (geometry, None))
        prepared = dict(lifecycle=lifecycle, observation=observation,
            result=qualified, geometry=geometry, planning_geometry=planning,
            enclosure=enclosure, current_tool=current_tool)
        with self._geometry_state_guard():
            if (not self._geometry_preparation_current(captured)
                    or previous_box is not getattr(self, '_regular_box_snapshot', None)):
                # Never combine raw geometry with another box cache owner.
                self._cancel_geometry_preparation(captured)
            self._regular_box_snapshot = prepared
            return planning

''' + text[end:]

old_box_call = '''        estimate = self._prepare_regular_box_snapshot(snapshot, estimate, transform)
        geometry_prepared_at = time.perf_counter()
'''
new_box_call = '''        try:
            estimate = self._prepare_regular_box_snapshot(snapshot, estimate, transform)
        except StreamResultCancelled:
            # A cache-owner race may cancel only this preparation. Recheck
            # original target/station/identity authority before reporting its
            # local pending code, so actual revocations keep their hard code.
            self._require_stream_ticket_current(ticket)
            raise
        geometry_prepared_at = time.perf_counter()
'''
assert text.count(old_box_call) == 1
text = text.replace(old_box_call, new_box_call, 1)

old_geometry_call = """        estimate, depth_for_remote, transform = self._prepare_snapshot_geometry(
            snapshot,
            stamp,
        )
        self._require_stream_ticket_current(ticket)
"""
new_geometry_call = """        try:
            estimate, depth_for_remote, transform = self._prepare_snapshot_geometry(
                snapshot,
                stamp,
            )
        except StreamResultCancelled:
            # Preserve actual target/identity/manual revocations before a
            # same-owner cache race reaches the local worker retry path.
            self._require_stream_ticket_current(ticket)
            raise
        self._require_stream_ticket_current(ticket)
"""
assert text.count(old_geometry_call) == 1
text = text.replace(old_geometry_call, new_geometry_call, 1)

# Parsing is a source-construction check only; no module imports or tests run.
ast.parse(text, filename=str(TARGET))
TARGET.parent.mkdir(parents=True, exist_ok=True)
TARGET.write_text(text)
assert SOURCE.read_text() == original, 'live source changed during candidate preparation'
manifest = dict(status='candidate_only_not_tested_not_deployed',
    production_source=str(SOURCE), production_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
    candidate_source=str(TARGET), candidate_sha256=hashlib.sha256(TARGET.read_bytes()).hexdigest(),
    source_change_scope=['geometry_preparation_capture_compute_cas',
        'snapshot_surface_coordinate_conversion_outside_locks',
        'independent_registration_capture_compute_cas', 'box_enclosure_outside_locks'],
    station_identity_logic_changed=False, thresholds_changed=False,
    production_source_changed=False, tests_run=False, deployed=False,
    remaining_outer_lock_span='observe_return_remote reached-view handoff caller retains original outer locks')
(HERE/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
print(json.dumps(manifest, indent=2))
