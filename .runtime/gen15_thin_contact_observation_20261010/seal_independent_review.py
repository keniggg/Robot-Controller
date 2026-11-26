#!/usr/bin/env python3
"""Seal a read-only source/evidence review; never import ROS or emit motion."""
from pathlib import Path
import hashlib
import json
import xml.etree.ElementTree as ET

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
NEW = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z')
STAGE = WORK / '.runtime/gen15_thin_contact_observation_20261010'
OUT = NEW / 'verification/gen15_thin_contact_view_gap'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ref(path):
    return {'path': str(path), 'sha256': sha(path)}


delivery_path = STAGE / 'delivery.json'
delivery = json.loads(delivery_path.read_text())
assert delivery['delivery_ready'] and delivery['all_delivery_files_frozen']
assert sha(delivery_path) == '1010dc5b7b37402f69dea8ac7590e3aeb721c7a749f290501db3852a1242204e'
assert sha(delivery['source_backup']) == delivery['source_backup_sha256']
source = {row['path']: row['sha256'] for row in delivery['files'] + delivery['test_files']}
assert all(sha(WORK / path) == digest for path, digest in source.items())
manifests = [json.loads((OUT / name).read_text()) for name in (
    'combined_r1_manifest.json', 'backend_environment_r2_manifest.json')]
assert all(m['source_unchanged'] is True for m in manifests)
assert manifests[0]['source_sha256'] == manifests[1]['source_sha256']
assert all(manifests[0]['source_sha256'][name] == digest for name, digest in source.items())
assert all(sha(OUT / name) == digest for name, digest in delivery['tests']['suites'].items())
assert sha(delivery['report']['path']) == delivery['report']['sha256']
assert sha(delivery['changes']['path']) == delivery['changes']['sha256']


def cases(name):
    return list(ET.parse(OUT / name).getroot().iter('testcase'))


combined = cases('combined_r1.xml')
rerun = cases('backend_environment_r2.xml')
targeted = cases('targeted_r1.xml')
assert len(combined) == 351 and len(rerun) == 1 and len(targeted) == 32
errors = [c for c in combined if c.find('error') is not None]
assert len(errors) == 1 and not any(c.find('failure') is not None for c in combined)
assert all(c.find('error') is None and c.find('failure') is None for c in rerun + targeted)
rerun_nodeid = manifests[1]['test_scope'][0]
rerun_file, rerun_name = rerun_nodeid.split('::', 1)
assert errors[0].get('file') == rerun_file
assert rerun_file.endswith('/' + rerun[0].get('file'))
assert errors[0].get('name') == rerun[0].get('name') == rerun_name
assert errors[0].get('line') == rerun[0].get('line')
assert len({(c.get('classname'), c.get('name')) for c in combined}) == 351

fixture_path = WORK / 'src/alicia_grasp_modes/tests/fixtures/gen15_thin_common_height_summary.json'
fixture = json.loads(fixture_path.read_text())
provenance = fixture['provenance']
audit_path = NEW.parents[1] / 'grasp_records' / provenance['record'] / 'keyframes_audits' / (
    provenance['source_audit_sha256'] + '.json')
assert sha(audit_path) == provenance['source_audit_sha256']
audit = json.loads(audit_path.read_text())
assert all(audit['remote_diagnostics']['tabletop_geometry'].get(k) == v
           for k, v in fixture['recorded_tabletop'].items())
assert all(audit.get(k) == v for k, v in fixture['recorded_search'].items())

report = {
    'version': 1,
    'reviewer': '/root/gen9_review',
    'reviewed': True,
    'disposition': 'no_blocking_findings_in_frozen_patch',
    'blocking_findings': [],
    'source_sha256': source,
    'production_source_sha256': {row['path']: row['sha256'] for row in delivery['files']},
    'delivery': ref(delivery_path),
    'source_backup': ref(delivery['source_backup']),
    'changes': ref(delivery['changes']['path']),
    'implementation_report': ref(delivery['report']['path']),
    'review_scope': 'Four production files, one new regression file, one existing forwarding-fixture update, and one explicitly partial recorded-summary fixture; read-only independent review.',
    'findings': [
        'The shared pure predicate accepts only finite numeric positive common-height extent strictly below the existing required overlap; bool/string/nonfinite/zero/reversed/sufficient inputs cannot establish this thin-height opportunity.',
        'Profile angle and both OBB-line reaches are copied from the actual generated proposal and the existing physical-reach calculation; no inferred historical angle mapping is added to production.',
        'Thin-height normalization is opt-in. Initial measured-view preflight retains include_thin=False and continues the existing learned/tilted contact search. Completed current zero-qualified search checks remain before mixed/follow-up opportunities.',
        'Supplement preparation repeats current ticket, identity, exact snapshot/registration source and measured-surface checks. A formerly thin direction with sufficient or absent/invalid current common height is not accepted as this bound thin-height opportunity.',
        'Whole-OBB aperture, maximum side reach, contact 2mm overlap, tilted measured overlap, CAD/collision, information gain, max-observation/deadline and full-path execution gates are unchanged. Observation evidence expressly grants no contact or motion authority.',
        'The actual generation-loop regression independently checks every new profile angle/reach against its real proposal and confirms a formerly successful tilted contact still materializes. Thin support-normal extent is not used to disprove tilted CAD contact.',
        'The existing supplement test retains its original source-coordinate assertions; only kwargs forwarding plus an include_thin=True assertion is added.',
    ],
    'tests': {
        'unique_passed': 351,
        'new_targeted_passed_included': 32,
        'combined_original_passed': 350,
        'combined_original_environment_setup_errors': 1,
        'same_nodeid_environment_rerun_passed': 1,
        'failed_final': 0,
        'not_additive': True,
        'same_source_and_tests_in_rerun': True,
        'rerun_environment': manifests[1]['environment'],
        'original_setup_error_retained': True,
        'evidence': [ref(OUT / name) for name in (
            'combined_r1.xml', 'combined_r1.log', 'combined_r1_manifest.json',
            'backend_environment_r2.xml', 'backend_environment_r2.log',
            'backend_environment_r2_manifest.json', 'targeted_r1.xml')],
        'reviewer_did_not_duplicate_test_runs': True,
    },
    'recorded_evidence': {
        'audit': ref(audit_path),
        'fixture_recorded_tabletop_fields_exactly_match_audit': True,
        'fixture_recorded_search_fields_exactly_match_audit': True,
        'original_six_missing_side_angles_all_exceed_whole_obb_aperture': True,
        'exact_minor_angle_was_already_sampled': True,
        'old_profile_to_angle_and_side_counts_not_retained': True,
        'constructed_profile_bindings_explicitly_labeled': True,
    },
    'limitations': [
        'This is a bounded software handoff repair, not a claim that GEN15 now has a feasible contact or executable second view.',
        'The old GEN15 audit lacks exact profile-index-to-angle/reach and current left/right point-count bindings. Synthetic current surfaces and explicitly constructed profile associations do not constitute a full recorded fused-point replay.',
        'GEN14 demonstrated that thin normal-height extent can coexist with adequate tilted contact. The patch preserves complete contact search and never replaces true tilted/CAD overlap by normal height.',
        'The first combined run was 350 passed plus one environment setup error, not all green. The same exact node subsequently passed with system NumPy/SciPy and unchanged source/test bytes. Counts are deduplicated.',
        'No source edits, ROS queries, driver commands, temperature access, deployment, or hardware validation were performed by this reviewer.',
    ],
}
path = OUT / 'independent_review.json'
path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(ref(path), ensure_ascii=False))
