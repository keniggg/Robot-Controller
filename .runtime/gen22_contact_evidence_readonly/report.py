import hashlib
import json
from pathlib import Path
import numpy as np

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
EXT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
NEW = EXT / 'ros_log/full_latest_restart_20261010T002347Z'
RECORD = EXT / 'grasp_records/20261010T132545.078718Z_69bac5676950480b80e6cae5cdc4f0ce'
assert Path('/media/zhuyupei/SanStand').is_mount()
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
audits = {}
paths = {}
for path in (RECORD / 'keyframes_audits').glob('*.json'):
    d = json.loads(path.read_text())
    if d.get('request_id') in (13, 33):
        audits[d['request_id']] = d
        paths[str(path)] = sha(path)
contact, view = audits[13], audits[33]
table = contact['remote_diagnostics']['tabletop_geometry']
gaps = view['observe_return']['measured_missing_sides']
selected = view['rows'][0]['observation_view']
selected_gap = next(g for g in gaps if g['angle_deg'] == 65.)
actual = []
for path in sorted((NEW / 'gen22_analysis/replay_inputs').glob('recorded_arrival*.npz')):
    data = np.load(str(path))
    camera = data['T_base_camera'][:3, 3]
    delta = camera - np.asarray(selected_gap['target_center_base_m'])
    jaw = np.asarray(selected_gap['jaw_axis_base'])
    actual.append(dict(file=str(path), sha256=sha(path), source_stamp_ns=int(data['source_stamp_ns']),
        camera_origin_base_m=camera.tolist(), signed_side_distance_m=float(jaw @ delta),
        projected_side_m=float(selected_gap['object_height_m'] * max(0., jaw @ delta / np.linalg.norm(delta)))))
sources = [
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/gripper_geometry.py',
    'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py']
report = dict(
    scope='read_only_GEN22_first_supplement_contact_evidence_and_second_view_direction',
    no_ros_calls=True, no_hardware_access=True, no_temperature_read=True, production_modified=False,
    source_sha256={p:sha(WORK / p) for p in sources}, recorded_audit_sha256=paths,
    contact_search=dict(request_id=13, snapshot_stamp_ns=contact['snapshot_stamp_ns'],
        funnel=contact['pipeline_funnel'], failed_search=view['observe_return']['failed_search'],
        bounded_proposal_count=table['bounded_proposal_count'], proposal_count=table['proposal_count'],
        materialized_total_count=table['materialized_total_count'], rejection_counts=table['rejection_counts'],
        required_contact_patch_overlap_m=table['required_contact_patch_overlap_m'],
        actual_fused_point_count=contact['multiview_surface']['point_count'],
        replay_geometry_single_frame_point_count=contact['replay_geometry']['object_points_count'],
        explanation=[
            'The logged 52/111 and 74/85 counts exceed the minimum 12 per side. No local surface-normal-angle gate exists in this helper.',
            'After jaw-band counting, the helper requires positive common support-normal height, at least 12 retained points per side, and positive common insertion-axis height. These failures share one reason code.',
            'With both logged counts >=12, the failure is a non-overlapping support-normal or insertion-axis robust interval; the saved log does not distinguish those two branches.',
            'This completed search rejected geometry before MoveIt. Consumer expiry independently delayed later planning; it is not the explanation for these geometric refusals.',
            'The 2466-point replay_geometry is not the 1727-point bound fused cloud. No exact fused point/side-mask dump was found in these sealed audits; this report does not claim exact per-learned-candidate reconstruction.'
        ]),
    measured_aperture_fitting_observation_gaps=gaps,
    common_height_summary=dict(min_m=min(g['measured_common_height_m'] for g in gaps),
        max_m=max(g['measured_common_height_m'] for g in gaps),
        exact_minor_axis_width_m=gaps[0]['whole_obb_width_m'],
        exact_minor_axis_required_opening_m=gaps[0]['required_open_width_m'],
        interpretation='Measured samples mainly provide a thin common height band. This is not proof that all tilted contact poses are impossible; the original tilt/CAD search remains necessary.'),
    second_view=dict(request_id=33, plan_id=view['plan_id'],
        planned_missing_side_gain=selected['observe_return_missing_side_gain'],
        selected_gap=selected_gap,
        actual_second_station_projection=actual,
        explanation=[
            'The selected 65 degree positive side is the weaker of two thin measured sides: 0.445 mm versus 0.523 mm. It is not merely a random additional camera roll.',
            'The recorded camera origins are beyond the selected positive side plane and predict about 6.822 mm of side exposure, compared with planned 6.2 mm and the 3 mm uncertainty condition.',
            'This is a geometric exposure prediction, not evidence of an observed wall, depth completeness, association, or collision-free contact.',
            'Second-station RGB identity did not qualify, so its new data were not accepted into the contact surface. No observed post-second-view bilateral gain or next contact result exists in this trial.'
        ]),
    recommended_next_evidence=[
        'Keep the existing contact requirements. Once second-view identity qualifies, measure the newly fused common support/insertion intervals and actual CAD overlap.',
        'If it still fails, record which bilateral branch failed plus each side robust support/insertion bounds, contact axes and fused surface binding. Counts alone cannot locate that failure.',
        'Inspect raw versus RGB-refined second-view measured depth to determine whether new wall evidence is absent or removed; do not declare gray side pixels to be target merely from appearance.'
    ])
out = NEW / 'gen22_analysis/contact_evidence_diagnostic.json'
assert not out.exists()
out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(dict(report=str(out), sha256=sha(out), actual_frames=len(actual),
    actual_exposure_range_m=[min(x['projected_side_m'] for x in actual), max(x['projected_side_m'] for x in actual)])))
