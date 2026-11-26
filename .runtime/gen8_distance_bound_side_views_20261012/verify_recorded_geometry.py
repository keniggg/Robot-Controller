#!/usr/bin/env python3
"""Offline provenance, counterexample and bounded proposal cost; no ROS API."""
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time

import numpy as np

STAGE = Path(__file__).resolve().parent
sys.path.insert(0, str(STAGE / 'src/alicia_grasp_modes/src'))
sys.path.insert(0, str(STAGE / 'src/alicia_flexible_grasp_supervisor/src'))
from alicia_grasp_modes.observe_return_visual import (
    distance_bound_missing_side_rotation, missing_side_view_gain)

ROOT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
SESSION = ROOT / 'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
FIXTURE = STAGE / 'src/alicia_grasp_modes/tests/fixtures/gen8_missing_side_distance_binding.json'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def turn(axis, angle):
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    theta = math.radians(angle)
    return np.eye(3) + math.sin(theta)*skew + (1.-math.cos(theta))*(skew @ skew)


def main():
    data = json.loads(FIXTURE.read_text())
    audit_path = ROOT / 'grasp_records' / data['record_id'] / 'keyframes_audits' / (data['original_audit_sha256']+'.json')
    assert digest(audit_path) == data['original_audit_sha256']
    audit = json.loads(audit_path.read_text())
    assert data['gaps'] == audit['observe_return']['measured_missing_sides']
    assert data['target_center_base_m'] == audit['replay_geometry']['obb_center_base_m']
    np.testing.assert_array_equal(data['support_normal_base'], np.asarray(audit['replay_geometry']['R_base_obb'])[:, 2])
    assert data['recorded_result'] == audit['outcome']
    mount = np.asarray(data['tool_from_camera'])
    assert hashlib.sha256(mount.tobytes()).hexdigest() == data['tool_camera_sha256']
    diagnosis = audit['observation_failure_diagnostics']
    rolls = sorted({row['camera_roll_offset_deg'] for row in diagnosis['observation_endpoint_rejections']})
    assert len(rolls) == 14
    cases, provenance = [], []
    for i, direction in enumerate(data['directions']):
        meta = direction['metadata']
        selected = [(j, row) for j, row in enumerate(diagnosis['observation_candidates'])
                    if row['camera_roll_offset_deg'] == 0.
                    and row['observation_view']['observe_return_directed_missing_side']['angle_deg'] == meta['angle_deg']]
        j, row = selected[0]
        original_metadata = row['observation_view']['observe_return_directed_missing_side']
        reconstructed_metadata = dict(original_metadata, camera_rotation_offset_deg=meta['minimum_required_rotation_deg'])
        assert reconstructed_metadata == meta
        camera = np.asarray(row['base_from_tool']) @ mount
        reconstructed_rotation = turn(meta['rotation_axis_base'], meta['minimum_required_rotation_deg']-45.) @ camera[:3, :3]
        np.testing.assert_allclose(direction['minimum_camera_rotation'], reconstructed_rotation, atol=1e-14, rtol=0.)
        old_rejected = [(j, r) for j, r in enumerate(diagnosis['observation_endpoint_rejections'])
                        if r['failure_code'] == 'OBSERVE_RETURN_MISSING_SIDE_NOT_EXPOSED'
                        and r['camera_tilt_offset_deg'] == meta['minimum_required_rotation_deg']]
        assert len(old_rejected) == direction['recorded_rejected_slot_count'] == 56
        exact_distances = sorted({r['camera_target_distance_m'] for _, r in old_rejected})
        assert direction['distances_m'] == sorted({round(d, 12) for d in exact_distances})
        provenance.append(dict(direction_index=i, candidate_index=j,
            base_transform_and_metadata_subtree='observation_failure_diagnostics.observation_candidates[%d]' % j,
            rotation_derivation='Rodrigues(axis, original minimum angle minus 45 deg) @ (recorded base_from_tool @ exact tool_from_camera)[:3,:3]',
            metadata_derivation='copy retained 45-degree metadata; camera_rotation_offset_deg replaced with original minimum_required_rotation_deg; inherited prediction fields are not assertions about reconstructed minimum pose',
            distances_derivation='unique rejected distances rounded to 12 decimal places in fixture; analysis below uses exact audit distances',
            exact_distances_m=exact_distances, rejected_indices=[k for k, _ in old_rejected]))
        for _, rejected in old_rejected:
            distance = rejected['camera_target_distance_m']
            roll = rejected['camera_roll_offset_deg']
            rotation = reconstructed_rotation @ turn([1., 0., 0.], roll)
            cases.append((i, distance, roll, rotation, meta))
    center = np.asarray(data['target_center_base_m'])
    old_center = np.asarray(data['gaps'][0]['target_center_base_m'])
    def original():
        return [missing_side_view_gain(data['gaps'], center-d*r[:, 0], .003)['ok']
                for _, d, _, r, _ in cases]
    def repaired():
        return [distance_bound_missing_side_rotation(data['gaps'], r, m, center, d, .003,
                    data['support_normal_base'], existing_upper_angle_deg=45.)
                for _, d, _, r, m in cases]
    assert len(cases) == 112 and not any(original())
    fixed = repaired()
    details = []
    for (i, distance, roll, rotation, metadata), (candidate, evidence) in zip(cases, fixed):
        assert missing_side_view_gain(data['gaps'], old_center-distance*rotation[:, 0], .003)['ok']
        assert evidence is not metadata
        assert missing_side_view_gain(data['gaps'], center-distance*candidate[:, 0], .003)['ok']
        if roll == 0.:
            details.append(dict(direction_index=i, distance_m=distance,
                original_angle_deg=metadata['camera_rotation_offset_deg'],
                repaired_angle_deg=evidence['camera_rotation_offset_deg'],
                repaired_original_gate=evidence['distance_bound_construction']['exact_original_gate']))
    timing = {}
    for name, operation in (('original_gain_screen_only', original), ('repair_112_slots_including_original_gain_screen', repaired)):
        times = []
        for _ in range(5):
            start = time.perf_counter(); operation(); times.append(time.perf_counter()-start)
        timing[name] = dict(samples_sec=times, median_sec=statistics.median(times), maximum_sec=max(times))
    report = dict(schema=1, passed=True, production_changed=False, no_ros_calls=True,
        inputs={str(FIXTURE):digest(FIXTURE), str(audit_path):digest(audit_path)},
        direct_subtrees=dict(gaps='observe_return.measured_missing_sides', center='replay_geometry.obb_center_base_m',
                             normal='replay_geometry.R_base_obb[:,2]', result='outcome'),
        derived_fixture_fields=provenance,
        candidate_count=112, original_gain_passed=0, repaired_gain_passed=112,
        candidate_slots_added=0, corrected_slots=112, roll_values_deg=rolls,
        per_distance_angles=details, timings=timing,
        limitations=['This timing covers bounded geometry helper work only, not complete base/mode generation, FK, strict IK, trajectory, execution or measured arrival.',
                     'Gain-passing repaired slots may still be rejected by unchanged FOV, arrival, support, CAD and strict path gates; no complete motion plan or hardware success is asserted.',
                     'Original retained gap centre and original 3 mm gate are unchanged; fixture derived rotations/distances are explicitly separated from verbatim audit fields.'])
    out = SESSION / 'gen8_analysis/distance_bound_counterexample.json'
    out.write_text(json.dumps(report, indent=2, sort_keys=True)+'\n')
    print(json.dumps(dict(passed=True, report=str(out), sha256=digest(out), count=112, timings=timing), indent=2))


if __name__ == '__main__':
    main()
