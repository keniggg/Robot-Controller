"""Request-local missing-view evidence; never a contact or motion certificate."""
from collections.abc import Mapping
import math

import numpy as np
from .observation_information_uncertainty import (
    PREDICTED_GAIN_POLICY, _positive_target, observation_resolvable_gain_target_m)
from alicia_flexible_grasp.grasp.gripper_geometry import insufficient_measured_common_height


def unqualified_box_precision_view_gaps(candidate, surface, camera_origin, config, gripper):
    """Direct observation at bounded RGB hypotheses with unresolved depth.

    This candidate has no grasp model or contact evidence. Its nominal narrow
    direction must fit the real aperture for improved measurements to help;
    its complete uncertainty is retained here, never trimmed into a grasp.
    The caller separately binds the candidate to the exact retained snapshot.
    """
    from alicia_flexible_grasp.vision.regular_box_inference import validate_box_precision_candidate
    try:
        candidate = validate_box_precision_candidate(candidate)
        source = candidate['source']
        identity = source['target_identity']
        if (surface.identity.epoch != identity['epoch']
                or surface.identity.track_id != identity['track_id']
                or source['stamp_ns'] not in surface.view_stamps_ns):
            return ()
        camera = np.asarray(camera_origin, dtype=float)
        center = np.asarray(candidate['center_base'])
        if camera.shape != (3,) or not np.all(np.isfinite(camera)) or np.linalg.norm(camera-center) <= 1e-9:
            return ()
        physical = min(float(config.max_inner_gap_m), float(gripper.max_inner_gap_m), .05)
        fit = float(config.opening_fit_clearance_each_side_m)
        if not math.isfinite(physical) or not 0. < physical <= .05 or not math.isfinite(fit) or not 0. <= fit < physical/2.:
            return ()
        size = np.asarray(candidate['size_xyz_m'])
        narrow = int(np.argmin(size[:2]))
        width, length = float(size[narrow]), float(size[1-narrow])
        if width+2.*fit > physical:
            return ()
        turn = min(candidate['empirical_yaw_uncertainty_rad'], math.atan2(length, width))
        uncertainty = max(0., width*math.cos(turn)+length*math.sin(turn)-width) + 2.*candidate['empirical_edge_uncertainty_m']
        target = candidate['targeted_view']
        jaw = np.asarray(target['jaw_axis_base'])
        normal = np.asarray(candidate['support_normal_base'])
        reference = np.array([0., 1., 0.] if abs(normal[0]) > .9 else [1., 0., 0.])
        basis_x = reference-normal*float(reference@normal)
        basis_x /= np.linalg.norm(basis_x)
        basis_y = np.cross(normal, basis_x)
        angle = math.degrees(math.atan2(float(jaw@basis_y), float(jaw@basis_x))) % 180.
        projection = float(jaw@(camera-center))
        signs = [-1, 1] if abs(projection) <= 1e-9 else [-1 if projection > 0. else 1]
        return (dict(failure_code='BOX_INFERENCE_PRECISION_VIEW_REQUIRED',
            view_deficit_kind='unqualified_box_depth_and_edge_precision',
            side_selection_role='precision_view_target_not_missing_measurement',
            measured_side_surfaces=False, angle_deg=angle, jaw_axis_base=jaw.tolist(),
            whole_obb_width_m=width, required_open_width_m=width+2.*fit,
            max_inner_gap_m=physical, opening_fit_clearance_each_side_m=fit,
            width_uncertainty_m=uncertainty, required_open_upper_m=width+uncertainty+2.*fit,
            missing_side_signs=signs, target_center_base_m=center.tolist(),
            object_height_m=float(size[2]), initial_camera_origin_base_m=camera.tolist(),
            source_view_stamps_ns=[source['stamp_ns']], target_epoch=identity['epoch'],
            target_track_id=identity['track_id'], candidate_sha256=candidate['candidate_sha256'],
            precision_view_candidate=candidate, targeted_view=target,
            contact_or_motion_authorized=False),)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return ()


def inferred_contact_precision_view_gaps(diagnostics, model, surface, camera_origin):
    """Request views of chosen faces/corners whose aperture budget is tight.

    ``missing_side_signs`` is the existing view generator's directional input;
    this typed record explicitly denotes precision targets, not absent measured
    surfaces. It contains no invented side samples or contact authorization.
    """
    from alicia_flexible_grasp.vision.regular_box_inference import RegularBoxInference
    try:
        if not isinstance(model, RegularBoxInference):
            return ()
        source = model.source
        identity = source['target_identity']
        if (surface.identity.epoch != identity['epoch']
                or surface.identity.track_id != identity['track_id']
                or source['stamp_ns'] not in surface.view_stamps_ns):
            return ()
        camera = np.asarray(camera_origin, dtype=float)
        center = np.asarray(model.center_base)
        if camera.shape != (3,) or not np.all(np.isfinite(camera)) or np.linalg.norm(camera-center) <= 1e-9:
            return ()
        result = []
        for row in diagnostics.get('surface_evidence_rejections', ()):
            if (row.get('failure_code') != 'BOX_INFERENCE_PRECISION_VIEW_REQUIRED'
                    or row.get('model_sha256') != model.model_sha256):
                continue
            target = dict(row['targeted_view'])
            jaw = np.asarray(target['jaw_axis_base'], dtype=float)
            width, uncertainty, upper, physical = [float(target[k]) for k in
                ('inferred_width_m', 'width_uncertainty_m', 'required_open_upper_m', 'physical_opening_m')]
            clearance = (upper-width-uncertainty)/2.
            if (jaw.shape != (3,) or not np.all(np.isfinite(jaw)) or abs(np.linalg.norm(jaw)-1.) > 1e-8
                    or not all(math.isfinite(v) for v in (width, uncertainty, upper, physical, clearance))
                    or not 0. < width <= width+2.*clearance <= physical <= .05
                    or uncertainty <= 0. or clearance < -1e-12):
                continue
            projection = float(jaw @ (camera-center))
            signs = [-1, 1] if abs(projection) <= 1e-9 else [-1 if projection > 0. else 1]
            result.append(dict(failure_code='BOX_INFERENCE_PRECISION_VIEW_REQUIRED',
                view_deficit_kind='chosen_box_face_precision',
                side_selection_role='precision_view_target_not_missing_measurement',
                measured_side_surfaces=False, angle_deg=float(row['angle_deg']),
                jaw_axis_base=jaw.tolist(), whole_obb_width_m=width,
                required_open_width_m=width+2.*clearance, max_inner_gap_m=physical,
                opening_fit_clearance_each_side_m=max(0., clearance),
                width_uncertainty_m=uncertainty, required_open_upper_m=upper,
                missing_side_signs=signs, target_center_base_m=center.tolist(),
                object_height_m=float(model.size_xyz_m[2]),
                initial_camera_origin_base_m=camera.tolist(),
                source_view_stamps_ns=[source['stamp_ns']],
                target_epoch=identity['epoch'], target_track_id=identity['track_id'],
                model_sha256=model.model_sha256, targeted_view=target,
                contact_or_motion_authorized=False))
        return tuple(sorted(result, key=lambda row: (row['required_open_width_m'], row['angle_deg'])))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return ()


def _normalized_observation_deficits(table, include_thin):
    """Preserve absent-side rows and measured positive-but-thin directions.

    A thin profile is not a contact rejection by itself. Only callers with a
    completed unsuccessful contact search can use these as observation input.
    """
    rows = table.get('surface_evidence_rejections', ())
    if not isinstance(rows, (tuple, list)):
        return ()
    result = list(rows)
    if not include_thin:
        return tuple(result)
    profiles = table.get('contact_boundary_profiles', ())
    if not isinstance(profiles, (tuple, list)):
        return tuple(result)
    required = table.get('required_contact_patch_overlap_m')
    for profile in profiles:
        if (not isinstance(profile, Mapping)
                or profile.get('contact_height_bounds_source') != 'fused_measured_bilateral_surface'
                or not insufficient_measured_common_height(profile.get('contact_height_bounds_m'), required)):
            continue
        result.append(dict(profile, failure_code='BILATERAL_SURFACE_EVIDENCE_MISSING',
            observation_deficit='insufficient_measured_common_height',
            required_contact_patch_overlap_m=float(required)))
    return tuple(result)


def bounded_bilateral_view_gaps(diagnostics, geometry, config, *, include_thin=False):
    """Require a missing measured side and a whole-OBB open-aperture fit.

    Local contact-band fits can coexist with body collisions at other angles.
    Only the independently recorded missing-surface direction is used here.
    Observation motion and every later contact need their own complete checks.
    """
    try:
        table = diagnostics['tabletop_geometry']
        if (not isinstance(table, Mapping)
                or table.get('plan_phase') != 'CONTACT_EXECUTION_PLAN'
                or table.get('contact_execution_gate_deferred') is not False):
            return ()
        rotation = np.asarray(geometry.axes_base, dtype=float)
        size = np.asarray(geometry.size_xyz_m, dtype=float)
        normal = np.asarray(geometry.support_normal_base, dtype=float)
        limit = float(config.max_inner_gap_m)
        clearance = float(config.opening_fit_clearance_each_side_m)
        if (rotation.shape != (3, 3) or size.shape != (3,) or normal.shape != (3,)
                or not all(np.all(np.isfinite(v)) for v in (rotation, size, normal))
                or np.any(size <= 0.)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0.)
                or abs(np.linalg.det(rotation) - 1.) > 1e-8
                or abs(np.linalg.norm(normal) - 1.) > 1e-8
                or np.dot(rotation[:, 2], normal) < 1. - 1e-5
                or not math.isfinite(limit) or not 0. < limit <= .05
                or not math.isfinite(clearance) or not 0. <= clearance < limit / 2.):
            return ()
        # Same support-plane angular convention as generate_tabletop_proposals.
        reference = np.array([0., 1., 0.] if abs(normal[0]) > .9 else [1., 0., 0.])
        basis_x = reference - normal * np.dot(reference, normal)
        basis_x /= np.linalg.norm(basis_x)
        basis_y = np.cross(normal, basis_x)
        if type(include_thin) is not bool:
            return ()
        rows = _normalized_observation_deficits(table, include_thin)
        result = []
        for row in rows:
            if not isinstance(row, Mapping) or row.get('failure_code') != 'BILATERAL_SURFACE_EVIDENCE_MISSING':
                continue
            keys = ('angle_deg', 'negative_reach_m', 'positive_reach_m', 'maximum_side_reach_m')
            values = [row.get(k) for k in keys]
            if any(isinstance(v, (bool, str)) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in values):
                continue
            angle, negative, positive, reach_limit = values
            if not (0. <= angle < 180. and 0. < negative <= reach_limit <= limit / 2.
                    and 0. < positive <= reach_limit):
                continue
            jaw = basis_x * math.cos(math.radians(angle)) + basis_y * math.sin(math.radians(angle))
            width = float(np.abs(rotation.T @ jaw) @ size)
            required = width + 2. * clearance
            if required > limit:
                continue
            detail = ({'observation_deficit': row['observation_deficit'],
                'contact_height_bounds_m': list(row['contact_height_bounds_m']),
                'required_contact_patch_overlap_m': row['required_contact_patch_overlap_m']}
                if row.get('observation_deficit') == 'insufficient_measured_common_height' else {})
            result.append(dict(failure_code='BILATERAL_SURFACE_EVIDENCE_MISSING', **detail,
                angle_deg=angle, jaw_axis_base=jaw.tolist(), whole_obb_width_m=width,
                required_open_width_m=required, max_inner_gap_m=limit,
                opening_fit_clearance_each_side_m=clearance,
                negative_reach_m=negative, positive_reach_m=positive,
                maximum_side_reach_m=reach_limit, contact_or_motion_authorized=False))
        return tuple(sorted(result, key=lambda row: (row['required_open_width_m'], row['angle_deg'])))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return ()


def measured_bilateral_view_gaps(diagnostics, geometry, config, surface,
                                  finger_geometry, initial_camera_origin, *, include_thin=False):
    """Annotate aperture-fitting directions using only retained measured points.

    Use the contact evaluator's independent footprint and robust jaw bands to
    choose a missing side. The original common-height result still determines
    whether observation is needed; intersected masks cannot rank side quality. These are observation proposals,
    never proof that an unseen surface exists or will be graspable.
    """
    from alicia_flexible_grasp.grasp.gripper_geometry import (
        _bilateral_surface_measurement_details, _MEASURED_SURFACE_TRIM_FRACTION)
    try:
        gaps = bounded_bilateral_view_gaps(diagnostics, geometry, config, include_thin=include_thin)
        center = np.asarray(geometry.center_base, dtype=float)
        normal = np.asarray(geometry.support_normal_base, dtype=float)
        camera = np.asarray(initial_camera_origin, dtype=float)
        if (center.shape != (3,) or camera.shape != (3,)
                or not np.all(np.isfinite(center)) or not np.all(np.isfinite(camera))
                or np.linalg.norm(camera - center) <= 1e-9):
            return ()
        minimum = max(12, config.min_contact_band_points)
        points = np.asarray(surface.points_base, dtype=float)
        support_height = (points - center) @ normal
        result = []
        for gap in gaps:
            jaw = np.asarray(gap['jaw_axis_base'])
            counts, lower, upper, _contact_masks, side_masks = _bilateral_surface_measurement_details(
                surface, center, jaw, -normal, finger_geometry, minimum, normal)
            if lower is not None and upper is not None:
                required = diagnostics['tabletop_geometry'].get('required_contact_patch_overlap_m')
                if not include_thin or not insufficient_measured_common_height((lower, upper), required):
                    continue  # Sufficient or invalid current evidence is not a thin-height gap.
            elif gap.get('observation_deficit') == 'insufficient_measured_common_height':
                # This explicitly bound thin-height opportunity must still be
                # positive and measurable in the current registered surface.
                continue
            # Counts/heights below describe each side before intersection;
            # they select an observation direction and never certify contact.
            masks = side_masks if isinstance(side_masks, tuple) else (None, None)
            side_counts = tuple(int(np.count_nonzero(mask)) if mask is not None else 0
                                for mask in masks)
            heights, height_bounds = [], []
            for mask in masks:
                values = support_height[mask] if mask is not None else ()
                quantiles = np.quantile(values, (_MEASURED_SURFACE_TRIM_FRACTION,
                    1. - _MEASURED_SURFACE_TRIM_FRACTION)) if len(values) else (0., 0.)
                heights.append(float(quantiles[1] - quantiles[0]))
                height_bounds.append([float(v) for v in quantiles] if len(values) else None)
            missing = tuple(sign for sign, count, height in zip((-1, 1), side_counts, heights)
                            if count < minimum or height <= 1e-9)
            if not missing:
                # Both sides have points but lack a common height. Improving
                # an already stronger side must not stand in for the weak one.
                weakest = min(heights)
                missing = tuple(sign for sign, height in zip((-1, 1), heights)
                                if height <= weakest + 1e-9)
            result.append(dict(gap, measured_common_height_m=(None if lower is None or upper is None else float(upper-lower)),
                missing_side_signs=list(missing),
                negative_measured_points=int(side_counts[0]), positive_measured_points=int(side_counts[1]),
                negative_measured_height_m=heights[0], positive_measured_height_m=heights[1],
                negative_support_height_bounds_m=height_bounds[0],
                positive_support_height_bounds_m=height_bounds[1],
                support_height_reference='target_center_along_support_normal',
                minimum_points_per_side=int(minimum), target_center_base_m=center.tolist(),
                missing_side_policy='insufficient_samples_or_weakest_independent_height',
                side_measurement_basis='before_common_support_intersection',
                object_height_m=float(geometry.size_xyz_m[2]),
                initial_camera_origin_base_m=camera.tolist(),
                source_view_stamps_ns=list(surface.view_stamps_ns),
                target_epoch=int(surface.identity.epoch), target_track_id=surface.identity.track_id))
        return tuple(result)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return ()


def missing_side_observation_span(gap, sign):
    """Bound the useful exposure by the retained opposite-side measurement.

    The height of the whole object overstates what a new face can contribute
    to a pair when the retained face covers only a short height interval.
    Quantile spans remain a planning proxy: they do not establish a continuous
    vertical face, occlusion-free depth, or an executable common contact band.
    With neither side measured, retain the existing first-side exploration;
    precision-target records likewise keep their separately typed policy.
    """
    if 'bilateral_unresolved_first_side_evidence' in gap:
        from .bilateral_unresolved_observation import unresolved_first_side_span
        return unresolved_first_side_span(gap, sign)
    height = float(gap['object_height_m'])
    if not math.isfinite(height) or height <= 0. or type(sign) is not int or sign not in (-1, 1):
        raise ValueError('invalid missing-side observation span input')
    audit = dict(observation_span_policy='whole_height_unpaired_observation',
        observation_span_m=height, common_contact_band_predicted=False,
        measured_registration_required=True, contact_or_motion_authorized=False)
    measurement_fields = {'negative_measured_points', 'positive_measured_points',
        'negative_measured_height_m', 'positive_measured_height_m', 'minimum_points_per_side'}
    if gap.get('failure_code') == 'BOX_INFERENCE_PRECISION_VIEW_REQUIRED':
        audit['observation_span_policy'] = 'typed_box_precision_height_prediction'
        return height, audit
    independent_fields = {'side_measurement_basis', 'negative_support_height_bounds_m',
        'positive_support_height_bounds_m', 'support_height_reference'}
    policy = gap.get('missing_side_policy')
    marked = (bool((measurement_fields | independent_fields).intersection(gap))
        or policy in ('insufficient_samples_or_weakest_common_height',
                      'insufficient_samples_or_weakest_independent_height'))
    if not marked:
        return height, audit  # Existing geometry-only proposals carry no measured-pair claim.
    legacy_common = (policy == 'insufficient_samples_or_weakest_common_height'
        and not independent_fields.intersection(gap))
    if (not measurement_fields.issubset(gap) or (not legacy_common
            and gap.get('side_measurement_basis') != 'before_common_support_intersection')):
        raise ValueError('retained side measurement is incomplete or has an unknown basis')
    minimum = gap['minimum_points_per_side']
    if type(minimum) is not int or minimum < 12:
        raise ValueError('invalid minimum measured side sample count')
    for side in ('negative', 'positive'):
        count, span = gap[side+'_measured_points'], gap[side+'_measured_height_m']
        if (type(count) is not int or count < 0 or isinstance(span, (bool, str))
                or not isinstance(span, (int, float)) or not math.isfinite(span) or span < 0.):
            raise ValueError('invalid retained side measurement')
    if legacy_common:
        # This explicit old schema describes common-height sample statistics,
        # not independent face spans. Preserve its unpaired exploration only;
        # it cannot supply the new retained-opposite-height measurement.
        audit['observation_span_policy'] = 'legacy_common_height_unpaired_observation'
        audit['legacy_measurement_basis'] = 'common_height_statistics_not_independent_face_span'
        return height, audit
    opposite = 'positive' if sign == -1 else 'negative'
    count = gap[opposite+'_measured_points']
    span = gap[opposite+'_measured_height_m']
    audit.update(opposite_measured_points=count, opposite_measured_span_m=float(span),
        opposite_side_sign=-sign, minimum_points_per_side=minimum)
    bounds = gap.get(opposite+'_support_height_bounds_m')
    if bounds is not None:
        if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
                or any(isinstance(v, (bool, str)) or not isinstance(v, (int, float))
                       or not math.isfinite(v) for v in bounds)
                or bounds[1] < bounds[0] or abs(bounds[1]-bounds[0]-span) > 1e-9):
            raise ValueError('retained opposite-side height bounds disagree with the span')
        audit['opposite_support_height_bounds_m'] = list(bounds)
    if count < minimum or span <= 1e-9:
        audit['observation_span_policy'] = 'first_side_exploration_opposite_unresolved'
        return height, audit
    height = min(height, float(span))
    audit.update(observation_span_policy='retained_opposite_height_span_prediction_v1',
        observation_span_m=height, common_contact_band_predicted=False,
        opposite_height_limits_useful_exposure=True)
    return height, audit


def missing_side_ray_projection(delta, jaw, half_width, sign):
    """Finite-distance exposure at the requested side, not the box centre.

    This is a directional plane projection, not a claim of an unoccluded real
    face. Near the side plane a centre ray overestimates exposure by an amount
    comparable to half the object width divided by camera distance.
    """
    side_ray = delta-sign*half_width*jaw
    return sign*float(jaw @ side_ray)/max(1e-12, float(np.linalg.norm(side_ray)))


def _center_projection_for_finite_side(required, half_width, camera_distance):
    """Invert the finite-plane ray at a fixed target-centred camera range."""
    ratio = half_width/camera_distance
    if required >= 1. or ratio >= 1.:
        return float('inf')
    return ratio*(1.-required**2)+required*math.sqrt(1.-ratio**2*(1.-required**2))


def missing_side_view_gain(gaps, camera_origin, depth_uncertainty_m, *, predicted_gain_target_m=None):
    """Screen existing views for predicted new exposure of a measured deficit.

    A radial approach or camera roll has zero directional gain. Prediction is
    screened by both visual uncertainty and any explicit source contact-band
    target. A smaller task target cannot lower measured resolution; actual
    registration/contact checks establish useful measured surface.
    """
    failure = dict(ok=False, code='OBSERVE_RETURN_MISSING_SIDE_NOT_EXPOSED',
                   contact_or_motion_authorized=False, measured_registration_required=True)
    try:
        camera = np.asarray(camera_origin, dtype=float)
        uncertainty = float(depth_uncertainty_m)
        target = observation_resolvable_gain_target_m(depth_uncertainty_m, predicted_gain_target_m)
        prediction = ({} if predicted_gain_target_m is None else dict(
            predicted_gain_target_m=float(predicted_gain_target_m), predicted_gain_policy=PREDICTED_GAIN_POLICY,
            prediction_only=True, certifies_new_view_perception=False))
        if (camera.shape != (3,) or not np.all(np.isfinite(camera))
                or not math.isfinite(uncertainty) or uncertainty < 0.):
            return dict(failure, code='OBSERVE_RETURN_VIEW_GAIN_INPUT_INVALID')
        accepted = []
        for gap in gaps:
            if 'bilateral_unresolved_first_side_evidence' in gap:
                from .bilateral_unresolved_observation import validate_unresolved_first_side_evidence
                validate_unresolved_first_side_evidence(
                    gap, expected_depth_uncertainty_m=uncertainty)
            center = np.asarray(gap['target_center_base_m'], dtype=float)
            initial = np.asarray(gap['initial_camera_origin_base_m'], dtype=float) - center
            delta = camera - center
            jaw = np.asarray(gap['jaw_axis_base'], dtype=float)
            height = float(gap['object_height_m'])
            half_width = .5 * float(gap['whole_obb_width_m'])
            if (any(v.shape != (3,) or not np.all(np.isfinite(v)) for v in (center, initial, jaw))
                    or abs(np.linalg.norm(jaw) - 1.) > 1e-8
                    or np.linalg.norm(initial) <= 1e-9 or np.linalg.norm(delta) <= 1e-9
                    or not math.isfinite(height) or height <= 0.
                    or not math.isfinite(half_width) or half_width <= 0.):
                continue
            original_projection = float(jaw @ (initial / np.linalg.norm(initial)))
            proposed_projection = float(jaw @ (delta / np.linalg.norm(delta)))
            for sign in gap['missing_side_signs']:
                if type(sign) is not int or sign not in (-1, 1):
                    continue
                span, span_audit = missing_side_observation_span(gap, sign)
                exposed = span * max(0., missing_side_ray_projection(delta,jaw,half_width,sign))
                previous = span * max(0., missing_side_ray_projection(initial,jaw,half_width,sign))
                # A radial-only change cannot buy new directional coverage.
                directional_gain = span*(max(0.,sign*proposed_projection)-max(0.,sign*original_projection))
                gain = min(exposed-previous, directional_gain)
                if (sign * float(jaw @ delta) > half_width + 1e-9
                        and exposed > target + 1e-9 and gain > target + 1e-9):
                    accepted.append(dict(angle_deg=gap['angle_deg'], missing_side_sign=sign,
                        **span_audit,
                        projected_missing_side_m=exposed, initial_projected_missing_side_m=previous,
                        predicted_new_side_gain_m=gain, depth_uncertainty_m=uncertainty, **prediction,
                        effective_gain_target_m=target,
                        exposure_geometry_policy='finite_distance_missing_side_plane_ray_v2',
                        projected_center_ray_side_m=span*max(0.,sign*proposed_projection),
                        directional_gain_cap_m=directional_gain,
                        camera_beyond_missing_side_plane_m=sign*float(jaw@delta)-half_width,
                        target_epoch=gap['target_epoch'], target_track_id=gap['target_track_id'],
                        source_view_stamps_ns=list(gap['source_view_stamps_ns'])))
        if not accepted:
            return failure
        best = max(accepted, key=lambda row: row['predicted_new_side_gain_m'])
        return dict(failure, **best, ok=True, code='OBSERVE_RETURN_PREDICTED_NEW_MISSING_SIDE')
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return dict(failure, code='OBSERVE_RETURN_VIEW_GAIN_INPUT_INVALID')


def distance_bound_missing_side_rotation(gaps, camera_rotation, metadata,
                                        target_center_base, camera_distance_m,
                                        depth_uncertainty_m, support_normal_base, *,
                                        existing_upper_angle_deg=None):
    """Repair only a rejected minimum-angle proposal at its actual centre/depth.

    Retained measurements are never recentered. An already accepted old pose
    is returned exactly. A failed minimum-angle slot may move along its own
    original direction inside its original angular interval; all downstream
    endpoint/path gates still apply. The upper-angle alternative is untouched.
    This bounded one-dimensional bracket search is not a global IK/path or
    angular-optimality proof. No additional candidate slot is created.
    """
    rotation = np.asarray(camera_rotation, dtype=float)
    center = np.asarray(target_center_base, dtype=float)
    normal = np.asarray(support_normal_base, dtype=float)
    distance, uncertainty = float(camera_distance_m), float(depth_uncertainty_m)
    if (rotation.shape != (3, 3) or center.shape != (3,) or normal.shape != (3,)
            or not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(center))
            or not np.all(np.isfinite(normal)) or abs(np.linalg.norm(normal)-1.) > 1e-8
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0.)
            or abs(np.linalg.det(rotation)-1.) > 1e-8
            or not math.isfinite(distance) or distance <= 0.
            or not math.isfinite(uncertainty) or uncertainty < 0.):
        raise ValueError('finite actual observation centre, distance and rotation required')
    gaps = tuple(g for g in gaps if g.get('target_epoch') == metadata.get('target_epoch')
                 and g.get('target_track_id') == metadata.get('target_track_id'))
    old_origin = center-distance*rotation[:, 0]
    old_gain = missing_side_view_gain(gaps, old_origin, uncertainty)
    if old_gain['ok']:
        return rotation, metadata
    lower = float(metadata['camera_rotation_offset_deg'])
    minimum = float(metadata['minimum_required_rotation_deg'])
    upper = float(metadata['maximum_rotation_deg'])
    axis = np.asarray(metadata['rotation_axis_base'], dtype=float)
    if (not all(math.isfinite(v) for v in (lower, minimum, upper))
            or not 0. < lower < upper <= 90. or abs(lower-minimum) > 1e-8
            or axis.shape != (3,) or not np.all(np.isfinite(axis))
            or abs(np.linalg.norm(axis)-1.) > 1e-8):
        return rotation, metadata
    # The live caller supplies the largest *actually generated* peer angle,
    # not merely the configuration cap. Standalone use retains the ordinary
    # geodesic's min(cap, angle_to_side); expanded families need explicit peers.
    if existing_upper_angle_deg is None:
        if metadata.get('proposal_tier') == 'geometry_directed_expansion':
            return rotation, metadata
        x, y, z = axis
        skew = np.array([[0.,-z,y], [z,0.,-x], [-y,x,0.]])
        radians = -math.radians(lower)
        initial_optical = (np.eye(3)+math.sin(radians)*skew+
            (1.-math.cos(radians))*(skew@skew)) @ rotation[:,0]
        wanted = -float(metadata['missing_side_sign'])*np.asarray(metadata['jaw_axis_base'])
        upper = min(upper, math.degrees(math.acos(float(np.clip(initial_optical @ wanted, -1.,1.)))))
    else:
        existing = float(existing_upper_angle_deg)
        if not math.isfinite(existing):
            raise ValueError('finite existing direction upper angle required')
        upper = min(upper, existing)
    if upper <= lower:
        return rotation, metadata
    selected = [g for g in gaps
        if (g.get('target_epoch') == metadata.get('target_epoch')
            and g.get('target_track_id') == metadata.get('target_track_id')
            and g.get('angle_deg') == metadata.get('angle_deg')
            and metadata.get('missing_side_sign') in g.get('missing_side_signs', ())
            and np.array_equal(np.asarray(g.get('jaw_axis_base')), np.asarray(metadata.get('jaw_axis_base'))))]
    if len(selected) != 1:
        return rotation, metadata
    gap = selected[0]
    gc = np.asarray(gap['target_center_base_m'], dtype=float)
    jaw = np.asarray(gap['jaw_axis_base'], dtype=float)
    initial = np.asarray(gap['initial_camera_origin_base_m'], dtype=float)-gc
    sign = metadata['missing_side_sign']
    height, _ = missing_side_observation_span(gap, sign)
    half_width = .5*float(gap['whole_obb_width_m'])
    if (any(v.shape != (3,) or not np.all(np.isfinite(v)) for v in (gc, jaw, initial))
            or abs(np.linalg.norm(jaw)-1.) > 1e-8 or np.linalg.norm(initial) <= 1e-9
            or not math.isfinite(height) or height <= 0.
            or not math.isfinite(half_width) or half_width <= 0.):
        return rotation, metadata
    previous = height*max(0.,missing_side_ray_projection(initial,jaw,half_width,sign))
    previous_center = height*max(0.,sign*float(jaw@initial)/float(np.linalg.norm(initial)))
    # Keep the generator's existing one-micrometre numerical proposal reserve.
    # Actual admission still invokes the unchanged original gate below.
    reserve = 1e-6
    x, y, z = axis
    skew = np.array([[0.,-z,y], [z,0.,-x], [-y,x,0.]])

    def proposal(angle):
        radians = math.radians(angle-lower)
        turn = np.eye(3)+math.sin(radians)*skew+(1.-math.cos(radians))*(skew@skew)
        candidate = turn @ rotation
        origin = center-distance*candidate[:, 0]
        delta = origin-gc
        length = float(np.linalg.norm(delta))
        if length <= 1e-9:
            return candidate, origin, False
        exposed = height*max(0.,missing_side_ray_projection(delta,jaw,half_width,sign))
        center_gain = height*max(0.,sign*float(jaw@delta)/length)-previous_center
        qualified = (float(candidate[:, 0] @ normal) < -1e-9
            and sign*float(jaw @ delta) >= half_width+reserve
            and exposed >= uncertainty+reserve
            and min(exposed-previous,center_gain) >= uncertainty+reserve)
        return candidate, origin, qualified

    if not proposal(upper)[2]:
        return rotation, metadata
    lo, hi = lower, upper
    # Deterministic bounded geometric work, independent of ROS/solver budgets.
    for _ in range(48):
        middle = .5*(lo+hi)
        if proposal(middle)[2]:
            hi = middle
        else:
            lo = middle
    if hi >= upper-1e-8:
        return rotation, metadata  # Existing upper slot already covers it.
    candidate, origin, _ = proposal(hi)
    gain = missing_side_view_gain((gap,), origin, uncertainty)
    all_gain = missing_side_view_gain(gaps, origin, uncertainty)
    if not gain['ok'] or not all_gain['ok'] or float(candidate[:, 0] @ normal) >= -1e-9:
        return rotation, metadata
    evidence = dict(metadata, **gain)
    evidence.update(camera_rotation_offset_deg=hi,
        original_minimum_required_rotation_deg=minimum,
        minimum_required_rotation_deg=hi,
        optimality_scope='bounded_actual_center_distance_failed_passed_bracket_only',
        distance_bound_construction=dict(
            policy='failed_minimum_slot_actual_center_and_distance',
            original_angle_deg=lower, constructed_angle_deg=hi,
            original_maximum_angle_deg=upper, target_center_base_m=center.tolist(),
            camera_distance_m=distance, camera_origin_base_m=origin.tolist(),
            retained_gap_center_base_m=gc.tolist(), retained_gap_recentered=False,
            original_gain=old_gain, exact_original_gate=gain,
            numeric_reserve_m=reserve, bisection_steps=48,
            global_angular_optimum_claimed=False, execution_authority=False))
    return candidate, evidence


def directed_missing_side_rotations(gaps, camera_rotation, support_normal,
                                    depth_uncertainty_m, minimum_camera_distance_m,
                                    maximum_rotation_deg=45., maximum_directions=2, *,
                                    allow_geometry_directed_expansion=False):
    """Generate a small, category-independent camera-direction proposal family.

    Rotate the current optical axis toward each measured weak side along its
    shortest great-circle path. The first angle is derived from the exact gain
    and whole-body side-plane inequalities, with one micrometre numerical
    reserve; the second is the bounded maximum in the original <=45 degree
    family. An explicit opt-in can add a second tier only when that family is
    empty and the measured gap requires >45 degrees. Its angles are derived
    from one and two depth-uncertainty units of gain, never a blind maximum-
    angle probe. These are unvalidated poses, not motion authorization. The
    old support-normal tilt family and all motion limits are independent.
    """
    try:
        rotation = np.asarray(camera_rotation, dtype=float)
        normal = np.asarray(support_normal, dtype=float)
        uncertainty, distance, maximum = map(float, (
            depth_uncertainty_m, minimum_camera_distance_m, maximum_rotation_deg))
        if (rotation.shape != (3, 3) or normal.shape != (3,)
                or not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(normal))
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0.)
                or abs(np.linalg.det(rotation)-1.) > 1e-8
                or abs(np.linalg.norm(normal)-1.) > 1e-8
                or not all(math.isfinite(v) for v in (uncertainty, distance, maximum))
                or uncertainty < 0. or distance <= 0. or not 0. < maximum <= 45.
                or type(maximum_directions) is not int or not 1 <= maximum_directions <= 2
                or type(allow_geometry_directed_expansion) is not bool):
            return ()
        optical = rotation[:, 0]
        directions, expanded_directions = [], []
        for gap in gaps:
            center = np.asarray(gap['target_center_base_m'], dtype=float)
            initial = np.asarray(gap['initial_camera_origin_base_m'], dtype=float) - center
            jaw = np.asarray(gap['jaw_axis_base'], dtype=float)
            height, width = float(gap['object_height_m']), float(gap['whole_obb_width_m'])
            if (any(v.shape != (3,) or not np.all(np.isfinite(v)) for v in (center, initial, jaw))
                    or abs(np.linalg.norm(jaw)-1.) > 1e-8 or np.linalg.norm(initial) <= 1e-9
                    or not math.isfinite(height) or height <= 0.
                    or not math.isfinite(width) or width <= 0.):
                continue
            initial_unit = initial/np.linalg.norm(initial)
            for sign in gap['missing_side_signs']:
                if type(sign) is not int or sign not in (-1, 1):
                    continue
                height, _ = missing_side_observation_span(gap, sign)
                wanted_optical = -sign * jaw
                previous = (height*max(0.,missing_side_ray_projection(initial,jaw,.5*width,sign)),
                            height*max(0.,float(sign*jaw@initial_unit)))
                required = max(_center_projection_for_finite_side(
                                   (previous[0]+uncertainty+1e-6)/height,.5*width,distance),
                               (previous[1]+uncertainty+1e-6)/height,
                               (.5 * width + 1e-6) / distance)
                if required >= 1.:
                    continue
                angle_to_side = math.acos(float(np.clip(optical @ wanted_optical, -1., 1.)))
                minimum_angle = max(0., angle_to_side - math.acos(required))
                in_original = minimum_angle <= math.radians(maximum) + 1e-12
                in_expansion = (allow_geometry_directed_expansion
                    and minimum_angle > math.radians(45.) + 1e-12
                    and minimum_angle <= math.radians(90.) + 1e-12)
                if not (in_original or in_expansion):
                    continue
                axis = np.cross(optical, wanted_optical)
                length = float(np.linalg.norm(axis))
                if length <= 1e-9:
                    continue
                axis /= length
                row = (minimum_angle, float(gap['required_open_width_m']),
                       gap, sign, axis, angle_to_side, previous, height, width)
                (directions if in_original else expanded_directions).append(row)

        def proposals(rows, expanded):
            result, selected_directions = [], []
            for minimum_angle, _width, gap, sign, axis, angle_to_side, previous, height, width in sorted(
                    rows, key=lambda item: (item[0], item[1], item[2]['angle_deg'], item[3])):
                wanted = -sign * np.asarray(gap['jaw_axis_base'])
                if any(float(wanted @ prior) > 1. - 1e-10 for prior in selected_directions):
                    continue
                if len(selected_directions) >= maximum_directions:
                    break
                # Preserve the original family's direction selection exactly.
                # Expanded directions consume a slot only after a valid proposal.
                if not expanded:
                    selected_directions.append(wanted)
                if expanded:
                    angles = [minimum_angle]
                    stronger_required = max(_center_projection_for_finite_side(
                                                (previous[0]+2.*uncertainty+1e-6)/height,.5*width,distance),
                                            (previous[1]+2.*uncertainty+1e-6)/height,
                                            (.5*width + 1e-6) / distance)
                    if stronger_required < 1.:
                        stronger_angle = max(0., angle_to_side - math.acos(stronger_required))
                        if (stronger_angle <= math.radians(90.) + 1e-12
                                and stronger_angle - minimum_angle >= 1e-9):
                            angles.append(stronger_angle)
                else:
                    upper = min(math.radians(maximum), angle_to_side)
                    angles = ((minimum_angle,) if abs(upper-minimum_angle) < 1e-9
                              else (minimum_angle, upper))
                x, y, z = axis
                skew = np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
                direction_result = []
                for angle in angles:
                    if angle <= 1e-9:
                        continue  # Centred zero-turn views already exist in the old library.
                    turn = np.eye(3) + math.sin(angle)*skew + (1.-math.cos(angle))*(skew@skew)
                    proposed = turn @ rotation
                    if float(proposed[:, 0] @ normal) >= -1e-9:
                        continue  # No upward/horizontal camera proposal is invented.
                    camera = np.asarray(gap['target_center_base_m']) - distance*proposed[:, 0]
                    gain = missing_side_view_gain((gap,), camera, uncertainty)
                    if not gain['ok']:
                        continue
                    metadata = dict(gain, orientation_source='measured_missing_side_geodesic',
                        camera_rotation_offset_deg=math.degrees(angle),
                        minimum_required_rotation_deg=math.degrees(minimum_angle),
                        maximum_rotation_deg=90. if expanded else maximum,
                        maximum_directions=maximum_directions,
                        maximum_candidates_per_direction=2, numeric_reserve_m=1e-6,
                        rotation_axis_base=axis.tolist(), jaw_axis_base=list(gap['jaw_axis_base']),
                        minimum_camera_distance_m=distance, observation_only=True,
                        direction_source='measured_bilateral_weak_side',
                        measured_target_geometry_direction_used=True, contact_candidate_yaw_used=False,
                        optimality_scope='minimum_distance_centered_view_information_model_only',
                        global_path_optimality_claimed=False)
                    if expanded:
                        metadata.update(proposal_tier='geometry_directed_expansion',
                            original_maximum_rotation_deg=maximum,
                            expanded_maximum_rotation_deg=90.,
                            expansion_reason='original_family_empty_and_measured_gap_requires_over_45_deg',
                            expansion_opt_in=True, original_family_candidate_count=0,
                            angle_generation_policy='minimum_turn_for_one_or_two_depth_uncertainty_gain',
                            maximum_angle_probe_generated=False)
                    direction_result.append((proposed, metadata))
                if expanded and direction_result:
                    selected_directions.append(wanted)
                    for _, metadata in direction_result:
                        metadata['geometry_derived_angles_deg'] = [
                            row[1]['camera_rotation_offset_deg'] for row in direction_result]
                result.extend(direction_result)
            return tuple(sorted(result, key=lambda item: item[1]['camera_rotation_offset_deg']))

        original = proposals(directions, expanded=False)
        return original or proposals(expanded_directions, expanded=True)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return ()


def bounded_existing_camera_rolls(offsets, maximum=25):
    """Choose dispersed optical-axis rolls already present in the old library."""
    try:
        values = tuple(float(value) for value in offsets)
        if (type(maximum) is not int or not 1 <= maximum <= 25 or not values
                or any(not math.isfinite(value) or abs(value) > 180. for value in values)):
            return ()
        def separation(a, b):
            return abs((a-b+180.) % 360. - 180.)
        chosen = [min(values, key=lambda value: (abs(value), values.index(value)))]
        while len(chosen) < min(maximum, 4):
            remaining = [value for value in values if all(separation(value, prior) > 1e-9 for prior in chosen)]
            if not remaining:
                break
            chosen.append(max(remaining, key=lambda value: (
                min(separation(value, prior) for prior in chosen), -abs(value), -values.index(value))))
        first = sorted(chosen, key=lambda value: (abs(value), values.index(value)))
        rest = sorted((value for value in values if all(separation(value, prior) > 1e-9 for prior in first)),
                      key=lambda value: (abs(value), values.index(value)))
        return tuple((first + rest)[:maximum])
    except (TypeError, ValueError, OverflowError):
        return ()


def diversified_observation_checks(variants, nominal_distance_m):
    """Interleave retained roll/distance families inside the unchanged budget.

    All inputs have already passed endpoint checks. This schedules checks;
    only the existing strict planner/following tests can make them reachable.
    """
    variants = tuple(variants)
    if not variants:
        return ()
    try:
        nominal = float(nominal_distance_m)
        if not math.isfinite(nominal) or nominal <= 0.:
            return variants
        unique_rolls = tuple(dict.fromkeys(float(v['camera_roll_offset_deg']) for v in variants))
        rolls = bounded_existing_camera_rolls(unique_rolls)
        distances = sorted(set(float(v['camera_target_distance_m']) for v in variants))
        if any(not math.isfinite(value) for value in (*rolls, *distances)):
            return variants
        distance_order = []
        for value in (min(distances, key=lambda d: (abs(d-nominal), d)), distances[0], distances[-1], *distances):
            if value not in distance_order:
                distance_order.append(value)
        groups = {roll: [v for v in variants if float(v['camera_roll_offset_deg']) == roll] for roll in rolls}
        result, cycle = [], 0
        while any(groups.values()):
            for index, roll in enumerate(rolls):
                if not groups[roll]:
                    continue
                preferred = distance_order[(cycle+index) % len(distance_order)]
                def key(v):
                    clearance = float(getattr(v.get('observation_envelope'), 'minimum_support_clearance_m', 0.))
                    return (abs(float(v['camera_target_distance_m'])-preferred),
                            float(v['camera_tilt_offset_deg']), -clearance,
                            int(v.get('preference_index',0)))
                selected = min(groups[roll], key=key)
                groups[roll].pop(next(i for i, item in enumerate(groups[roll]) if item is selected))
                result.append(selected)
            cycle += 1
        return tuple(result)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return variants
