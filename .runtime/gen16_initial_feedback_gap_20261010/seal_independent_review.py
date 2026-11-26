#!/usr/bin/env python3
"""Read-only evidence/source checks followed by an external review record."""
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
NEW = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z')
STAGE = WORK / '.runtime/gen16_initial_feedback_gap_20261010'
OUT = NEW / 'verification/gen16_initial_feedback_gap'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ref(path):
    return {'path': str(path), 'sha256': sha(path)}


delivery_path = STAGE / 'delivery.json'
delivery = json.loads(delivery_path.read_text())
assert delivery['delivery_ready'] and delivery['all_delivery_files_frozen']
source = {row['path']: row['sha256'] for row in delivery['files'] + delivery['test_files']}
assert len(delivery['files']) == 4 and len(source) == 6
assert all(sha(WORK / name) == digest for name, digest in source.items())
combined = json.loads((OUT / 'combined_r1_manifest.json').read_text())
rerun = json.loads((OUT / 'task_late_tombstone_r2_manifest.json').read_text())
assert combined['exit_code'] == rerun['exit_code'] == 0
assert combined['source_unchanged'] and rerun['source_unchanged']
assert all(rerun['source_sha256'][name] == digest for name, digest in source.items())
changed_test = 'src/alicia_grasp_modes/tests/test_initial_feedback_bracket_gap.py'
assert [name for name in combined['source_sha256'] if
        combined['source_sha256'][name] != rerun['source_sha256'][name]] == [changed_test]


def cases(name):
    return list(ET.parse(OUT / name).getroot().iter('testcase'))


original_cases = cases('combined_r1.xml')
strengthened = cases('task_late_tombstone_r2.xml')
assert len(original_cases) == 300 and len(strengthened) == 1
assert all(c.find('failure') is None and c.find('error') is None and c.find('skipped') is None
           for c in original_cases + strengthened)
nodeid = rerun['test_scope'][0]
file, name = nodeid.split('::', 1)
old = [c for c in original_cases if c.get('file') == file and c.get('name') == name]
assert len(old) == 1 and strengthened[0].get('name') == name
assert file.endswith(strengthened[0].get('file'))
assert len({(c.get('file'), c.get('name')) for c in original_cases}) == 300
new_count = sum(c.get('file') == changed_test for c in original_cases)
assert new_count == 25

timeline_path = NEW / 'gen16_analysis/accepted_feedback_bracket_timeline.json'
timeline = json.loads(timeline_path.read_text())
fixture_path = WORK / 'src/alicia_grasp_modes/tests/fixtures/gen16_feedback_bracket_gap.json'
fixture = json.loads(fixture_path.read_text())
assert sha(timeline_path) == fixture['provenance']['source_report_sha256']
for key in ('selection_stamp_ns', 'source_stamp_ns', 'last_good_source_stamp_ns',
            'actual_nearest_feedback', 'next_frames'):
    assert fixture[key] == timeline[key]
assert fixture['first_failure_observed_ns'] == timeline['source_timeline']['failure_ns']

report = {
    'version': 1,
    'reviewer': '/root/gen9_review',
    'reviewed': True,
    'disposition': 'no_blocking_findings_in_frozen_patch',
    'blocking_findings': [],
    'source_sha256': source,
    'production_source_sha256': {row['path']: row['sha256'] for row in delivery['files']},
    'delivery': ref(delivery_path),
    'source_backup': ref(STAGE / 'source_before.tar'),
    'scope': 'Initial stationary observe_return source with both same-epoch accepted samples present but interval greater than the unchanged 200 ms interpolation limit. No new arrival-station or frozen-contact permission.',
    'first_cause': {
        'recorded_feedback_span_ns': 200008830,
        'unchanged_maximum_span_ns': 200000000,
        'source_rejected_not_interpolated': True,
        'original_behavior': 'The initial station wrapper permanently invalidated its marker, then frame-completion qualification failed and default lose=True made target loss irreversible.',
        'recorded_next_source_bracket_span_ns': 113602517,
        'evidence': ref(timeline_path),
    },
    'reviewed_invariants': [
        'The exceptional frame is still rejected. The typed receipt carries both measured sides and their strictly excessive span, source_qualified=False, identity_verified=False, false ObjectPose, empty mask, and no metric/motion authority.',
        'The original real reference must still be younger than 0.8 seconds when the wait is published. The frame-completion allowance is cleared; no identity-completion extension is accepted, and repeated bad frames keep the same reference/deadline.',
        'Producer validation repeats under the publication input lock. Same generation, selection, epoch, camera/config context, fixed anchor/plane, untouched reference and all observed joint deviations within the existing 0.004 rad bound are required.',
        'Remote quarantine preserves identity only, cancels old pending inference, invalidates geometry and preview/cache state, and blocks old tickets. Recovery requires a new complete ObjectPose/mask/status join, unchanged current feedback-bracket gate, original support quality and unique measured RGB identity checks.',
        'Recovery receipts include the newly qualified actual accepted-feedback endpoints. Consumers independently apply the unchanged 200 ms interpolation gate to the new source, reject endpoints in the future or preceding the rejected source, and retain the original station and deadline binding.',
        'The initial task preflight collector now recognizes the explicit new kind and pins gap_kind. It completes the real typed recovery, requires replanning, and submits no physical action from the receipt itself.',
        'Only validated older gap tombstones are ignored after complete newer recovery. Six object/mask/status orderings and task-side old typed geometry notices are tested.',
        'Missing one or both feedback sides, moved/out-and-back joints, manual ownership, changed control epoch/camera, invalid evidence/authority fields, expired reference, or unqualified recovery retain rejection. Existing support-gap rules and non-initial phases are not widened.',
    ],
    'review_finding_resolved': {
        'finding': 'InitialPreflightRecoveryCollector originally created recovery entries only for support_measurement_gap, which would leave the task waiting despite producer and remote recovery.',
        'resolution': 'Explicit FEEDBACK_GAP admission with pinned kind and original receipt validation; exercised through the actual task preflight token and three-topic callbacks.',
    },
    'tests': {
        'unique_passed': 300,
        'failed': 0,
        'new_cases_included': 25,
        'combined_passed': 300,
        'strengthened_same_nodeid_rerun_passed': 1,
        'not_additive': True,
        'production_sha_unchanged_for_rerun': True,
        'rerun_change': 'Added task late-tombstone and old geometry-notice assertions to one existing new regression; only that test was repeated.',
        'environment': rerun['environment'],
        'evidence': [ref(OUT / name) for name in (
            'combined_r1.xml', 'combined_r1.log', 'combined_r1_manifest.json',
            'task_late_tombstone_r2.xml', 'task_late_tombstone_r2.log',
            'task_late_tombstone_r2_manifest.json')],
        'reviewer_did_not_duplicate_test_runs': True,
    },
    'limitations': [
        'Real GEN16 timestamps and accepted-feedback values are preserved in the fixture, but the multi-node process regression uses a time translation and synthetic RGB-D target. It is not replay of the recorded image pixels or proof of live recovery.',
        'The recorder uses a different subscriber; its receipt times do not prove the exact perception callback cache contents at failure.',
        'This repair is limited to initial stationary observation planning. It does not claim to repair every missing-feedback mode or add recovery permission during supplemental-station or contact motion.',
        'No source changes, ROS or temperature queries, hardware commands, deployment, or live grasp verification were performed by this reviewer.',
    ],
}
if delivery.get('report'):
    report['implementation_report'] = ref(delivery['report']['path'])
    assert report['implementation_report']['sha256'] == delivery['report']['sha256']
if delivery.get('changes'):
    report['changes'] = ref(delivery['changes']['path'])
    assert report['changes']['sha256'] == delivery['changes']['sha256']
path = OUT / 'independent_review.json'
path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(ref(path), ensure_ascii=False))
