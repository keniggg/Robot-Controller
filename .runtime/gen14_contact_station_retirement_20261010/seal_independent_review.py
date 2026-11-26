"""Seal the independently read review; no ROS access or test execution."""
from pathlib import Path
from collections import Counter
import hashlib
import json
import xml.etree.ElementTree as ET

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z/gen14_analysis/contact_station_retirement')
STAGE = WORK / '.runtime/gen14_contact_station_retirement_20261010'


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


delivery_path = STAGE / 'delivery_v2.json'
delivery = json.loads(delivery_path.read_text())
assert delivery['all_delivery_files_frozen'] and delivery['delivery_ready']
production = {item['path']: item['sha256'] for item in delivery['files']}
source = dict(production, **{item['path']: item['sha256'] for item in delivery['test_files']})
assert len(production) == 9 and len(source) == 10
for name, expected in source.items():
    assert ref(WORK / name)['sha256'] == expected, name

replay_path = OUT / 'sealed_continuous_spatial_roi_replay.json'
replay = json.loads(replay_path.read_text())
assert replay['production_source_sha256'] == production
frames = replay['frames']
ready = [f for f in frames if f['state'] == 'ready']
assert len(frames) == 301 and len(ready) == 60
assert all(f['state'] == 'ready' for f in frames[:60])
assert frames[60]['source_stamp_ns'] == 1791612206315101623
assert frames[60]['detail'] == 'perception_failure: metric_ambiguity_reference_changed'
assert frames[60]['before']['reference_pose_invalidated'] is True
assert frames[60]['before']['reference_source_ns'] == 1791612206114860296
assert all(f['station_marker_present'] is False for f in frames)
assert all(not f['detected'] for f in frames[60:])
assert all(f['published_source_ns'] == f['source_stamp_ns'] for f in ready)
for f in ready:
    evidence = f['geometry_metrics']['current_measured_support_region']
    assert evidence['historical_pixels_counted'] == 0
    assert evidence['footprint_expansion_m'] == 0
assert replay['maximum_replay_source_gap_sec'] < .8

xml_path = OUT / 'spatial_combined_r1.xml'
xml = ET.fromstring(xml_path.read_bytes())
cases = list(xml.iter('testcase'))
failed = [c for c in cases if c.find('failure') is not None]
assert len(cases) == 834 and len(failed) == 1
assert not list(xml.iter('error')) and not list(xml.iter('skipped'))
baseline_path = OUT / 'baseline_spatial_old_assertion/result.json'
baseline = json.loads(baseline_path.read_text())
assert baseline['baseline_failure_confirmed'] and baseline['same_nodeid_and_exact_failure_message']
assert baseline['current_suite'] == ref(xml_path)
assert baseline['baseline_failure_message'] == baseline['current_failure_message']
test_manifest_path = OUT / 'spatial_combined_r1_manifest.json'
test_manifest = json.loads(test_manifest_path.read_text())
for name, expected in test_manifest.items():
    assert ref(WORK / name)['sha256'] == expected, name
assert all(test_manifest[name] == expected for name, expected in source.items())

old_path = OUT / 'recorded_continuous_frame_replay.json'
old = json.loads(old_path.read_text())
assert sum(f['state'] == 'ready' for f in old['frames']) == 24
assert 'rgb_instance_reaches_search_boundary' in old['frames'][24]['detail']
assert frames[24]['state'] == 'ready'
ambiguity_path = OUT / 'recorded_spatial_roi_first_ambiguity.json'
ambiguity = json.loads(ambiguity_path.read_text())['frames'][-1]
assert ambiguity['segmentation']['metric_matches'] == 2

report = dict(
    reviewed=True,
    disposition='no_blocking_findings_in_frozen_patch_with_documented_existing_test_failure',
    blocking_findings=[],
    scope='Independent source review of exact GEN14 station retirement plus bounded contact spatial ROI; sealed evidence inspected without rerunning tests or ROS/hardware actions.',
    source_sha256=source,
    production_source_sha256=production,
    delivery=ref(delivery_path),
    patch=ref(STAGE / 'changes_v2.diff'),
    backups=[ref(STAGE / 'source_before.tar'), ref(STAGE / 'source_before_spatial_roi.tar')],
    tests=dict(passed=833, failed=1, errors=0, skipped=0, total=834,
        report=ref(xml_path), source_manifest=ref(test_manifest_path),
        baseline_failure=ref(baseline_path),
        existing_failure_nodeid=baseline['nodeid'],
        existing_failure_message=baseline['current_failure_message'],
        boundary='The unchanged legacy negative test expects a later reason string. Old and new source reject at the same earlier independent-geometry gate. This is not reported as 834 passing tests. No assertion or acceptance gate was relaxed.'),
    replay=ref(replay_path),
    replay_passed=True,
    replay_passed_scope='Pass means artificial early crop clipping is removed while current geometry and finite owner checks remain enforced. It does not mean continuous visual readiness, complete motion validation, deployment, or physical grasp success.',
    replay_observations=dict(total=301, ready=60, all_ready=False,
        status_counts=[dict(state=k[0], detail=k[1], count=v) for k, v in Counter((f['state'], f['detail']) for f in frames).items()],
        original_replay=ref(old_path), old_ready=24,
        original_boundary_source_ns=old['frames'][24]['source_stamp_ns'], original_boundary_now_ready=True,
        first_later_unavailable_source_ns=frames[60]['source_stamp_ns'],
        first_later_unavailable=frames[60]['detail'],
        last_good_source_age_at_current_source_sec=(frames[60]['source_stamp_ns']-frames[60]['before']['reference_source_ns'])*1e-9,
        first_later_unavailable_segmentation_evidence=ref(ambiguity_path),
        current_candidate_count=ambiguity['segmentation']['candidate_count'],
        current_metric_matches=ambiguity['segmentation']['metric_matches'],
        support_metrics=ambiguity['segmentation']['support_metrics'],
        maximum_source_gap_sec=replay['maximum_replay_source_gap_sec'],
        historical_pixels_counted=0, footprint_expansion_m=0.,
        station_marker_present_in_replayed_frames=False,
        all_ready_publications_bound_to_current_source=True,
        no_detected_geometry_published_after_ambiguity=True),
    findings=[
        'The prepare/retire handshake binds qualified observation, selection, session, track, target/control epochs, contact plan ID/content digest/source, phase ID/start and live task state. Both participant ACKs are checked; accepted joint feedback and unchanged bound-plan validation are checked again before the unchanged strict executor.',
        'Successful retirement removes stationary marker/computation privileges and increments a version so in-flight old-station frames cannot commit. It does not assert controller motion, grant motion authority, or publish geometry.',
        'The retained ROI is a separate read-only copy of base footprint, support plane and measured height. It projects under each exact current camera TF and counts only actual current depth within the unexpanded footprint. No historical RGB, mask, depth, stationary age allowance or joint pose enters the new spatial proposal.',
        'The independent contact API cannot be combined with arrival permissions. It leaves current raw association, trusted core, RGB validity, spatial current-depth count/area ratio, support, source age and boundary checks active. Arrival probable-foreground behavior is not enabled by contact spatial input.',
        'Context is checked before processing and under the shared input RLock again before publication after RGB work. Source configuration, camera/model/source identity, frozen anchor/plane, qualified measurement digest, selection/control epoch, session and phase deadlines, track, active state and manual takeover remain bound. A failed or observed changed context is permanently removed.',
        'Only active MOVE_PREGRASP and APPROACH_TARGET in the original contact_replan phase use the ROI. PLAN_PREGRASP, close, stop/inactive, phase changes, epoch and selection changes retire it. The short handshake deadline is not repurposed as spatial duration; the existing finite phase/session deadlines are never extended.',
        'The producer does not observe the bound task plan directly. Safety of this restricted spatial context relies on the inspected current observe_return lifecycle: successful retirement follows the final contact freeze; no plan replacement occurs inside MOVE_PREGRASP to APPROACH_TARGET, and replanning/stop leaves allowed states. _freeze_execution_plan alone does not emit a phase change. Future in-place plan replacement would require explicit context revocation.',
        'Initial direct grasp and paths with no successfully retired qualified supplementary observation have no contact spatial context and retain their prior behavior.',
        'The later error is not old-reference expiry: current source is 0.200241327 s after the last accepted source, with three depth candidates and two matches. Accepted motion invalidates the stationary ambiguity reference, so the unchanged conservative resolver refuses current geometry. This does not prove normal physical occlusion or make ambiguity safe to accept.',
        'Existing frozen-contact semantics preserve the bound plan through unavailable/stale close-range observations once allow_target_occlusion is set. Current valid identity/drift checks remain active. Therefore the later conservative unavailable state is not a deployment blocker for this ROI repair; perception is not disabled and ambiguity recovery is not enlarged.'
    ],
    tested_boundary_examples=[
        'Fresh current-depth publication through measured movement for longer than completed .8-second handshake, with no arrival flag or station completion token.',
        'Manual takeover, control epoch, selection, track, phase identity/start, state/inactive, lost target, config, camera/model, anchor/plane, phase deadline and stale source permanently revoke context.',
        'Transient PLAN_PREGRASP/CLOSE/STOP/inactive phase and epoch callbacks cannot be undone by restoring a later MOVE state.',
        'Cancellation injected during RGB refinement rejects publication and does not advance last_good_source_stamp_ns.',
        'Supplying both contact spatial and arrival authority is rejected.'
    ],
    limitations=replay['limitations'] + [
        'The 301 selected recorded frames do not reproduce the complete live ROS callback schedule, transport or load. Inert transport/static fixtures are explicitly documented by the replay.',
        'This review does not claim RGB remained available throughout the motion or that the later matching ambiguity is caused solely by physical occlusion.',
        'The actual recorded terminal failure was the separate held-axis approach endpoint residual; improved perception alone is not a complete grasp fix.',
        'No production source was changed by this reviewer, no duplicate tests were run, and no ROS/hardware access, deployment or physical motion was performed.'
    ],
    deployed=False, actual_controller_motion_confirmed=False, physical_grasp_success=False)
path = OUT / 'contact_spatial_roi_independent_review.json'
path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(ref(path), ensure_ascii=False))
