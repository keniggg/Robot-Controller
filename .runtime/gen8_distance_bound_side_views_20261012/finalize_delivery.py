#!/usr/bin/env python3
"""Freeze reviewed isolated source and offline evidence. Does not install."""
import difflib
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
SESSION = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
OUT = SESSION / 'verification/gen8_distance_bound_side_views'
PRODUCTION = (
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py',
    'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
    'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
)
NEW = (
    'src/alicia_grasp_modes/tests/test_gen8_missing_side_distance_binding.py',
    'src/alicia_grasp_modes/tests/fixtures/gen8_missing_side_distance_binding.json',
    'src/alicia_grasp_modes/tests/test_gen8_distance_bound_independent.py',
)
MODIFIED_TEST = ('src/alicia_grasp_modes/tests/test_observation_variant_local_reuse.py',)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    baseline = json.loads((STAGE / 'base_sha256.json').read_text())
    modified = [rel for rel, expected in baseline.items() if sha(STAGE / rel) != expected]
    assert set(modified) == set(PRODUCTION + MODIFIED_TEST), modified
    assert all(sha(WORK / rel) == baseline[rel] for rel in PRODUCTION + MODIFIED_TEST)
    assert all(not (WORK / rel).exists() for rel in NEW)
    tests = ET.parse(OUT / 'frozen_combined.xml').getroot().find('testsuite').attrib
    assert int(tests['tests']) == 79 and all(int(tests[k]) == 0 for k in ('errors', 'failures', 'skipped'))
    analysis = SESSION / 'gen8_analysis/distance_bound_counterexample.json'
    report = json.loads(analysis.read_text())
    assert report['passed'] and report['original_gain_passed'] == 0 and report['repaired_gain_passed'] == 112
    files, patch = [], []
    for rel in PRODUCTION + MODIFIED_TEST + NEW:
        old = (WORK / rel).read_text() if rel in baseline else ''
        new = (STAGE / rel).read_text()
        patch.extend(difflib.unified_diff(old.splitlines(keepends=True), new.splitlines(keepends=True),
            fromfile='a/'+rel if rel in baseline else '/dev/null', tofile='b/'+rel))
        files.append(dict(path=rel, base_sha256=baseline.get(rel), sha256=sha(STAGE / rel),
                          kind='production' if rel in PRODUCTION else ('test' if '/tests/test_' in rel else 'fixture')))
    patch_path = STAGE / 'delivery.patch'
    patch_path.write_text(''.join(patch))
    receipt = dict(schema=1, passed=True, stage=str(STAGE), installed=False, production_changed=False,
        files=files, source_sha256={r['path']:r['sha256'] for r in files},
        production_sha256={r['path']:r['sha256'] for r in files if r['kind']=='production'},
        base_sha256={r['path']:r['base_sha256'] for r in files},
        baseline_snapshot_file_count=len(baseline), baseline_manifest_sha256=sha(STAGE / 'base_sha256.json'),
        patch=dict(path=str(patch_path),sha256=sha(patch_path)),
        tests=dict(passed=79, newly_added=50, cache_regression=29, failed=0, errors=0, skipped=0, seconds=float(tests['time']),
            xml=str(OUT/'frozen_combined.xml'),xml_sha256=sha(OUT/'frozen_combined.xml'),
            log=str(OUT/'frozen_combined.log'),log_sha256=sha(OUT/'frozen_combined.log')),
        sealed_counterexample=dict(path=str(analysis),sha256=sha(analysis)),
        support_scripts={str(STAGE / name):sha(STAGE/name) for name in ('verify_recorded_geometry.py','finalize_delivery.py')},
        behavior='Rebind only previously rejected minimum-angle slots to their actual frozen centre and per-slot distance within the same existing direction and actual peer upper angle, before every original endpoint gate.',
        preserved=['all already gain-passing old poses','upper angle alternatives','retained gap centres and source binding',
            'original 3 mm uncertainty and original strict gain gate','original per-direction finite candidate counts',
            'FOV, arrival, support, CAD, strict path and measured registration gates',
            'all ROS/solver deadlines, budgets, iterations and collision sampling'],
        qualification_limits=['No live ROS planning service or motion was called.',
            'Independent lifecycle combination remains separately owned by reviewer; root full-generator replay binds the exact frozen source and original endpoint gates below.',
            'No global angular optimum, full path existence, actual arrival or grasp success is claimed.'])
    evidence = {}
    for label in ('baseline', 'candidate'):
        path = SESSION / ('gen8_analysis/full_generator_%s/result.json' % label)
        data = json.loads(path.read_text())
        assert data['passed'] and data['all_original_passing_poses_preserved'] and data['frozen_reference_hash_exact']
        assert data['passing_count'] == (106 if label == 'baseline' else 218)
        evidence[label] = dict(path=str(path), sha256=sha(path),
            passing_count=data['passing_count'], rejected_count=data['rejected_count'],
            elapsed_sec=data['elapsed_sec'], full_path_checked=False)
    receipt['root_exact_source_full_generator_replay'] = evidence
    old_case = SESSION / 'gen8_analysis/cache_fixture_baseline.xml'
    old_result = ET.parse(old_case).getroot().find('testsuite').attrib
    assert int(old_result['failures']) == 27 and int(old_result['tests']) == 29
    receipt['existing_fixture_repair'] = dict(path=MODIFIED_TEST[0],
        baseline_xml=str(old_case), baseline_xml_sha256=sha(old_case),
        baseline_failures=27, baseline_passed=2,
        change='Explicitly admit the local cache fixture source; retain all 26 invalidation cases and audit-copy independence assertions. No production source or arrival gate is bypassed.')
    independent = WORK / '.runtime/gen8_end_to_end_review_20261012/test_distance_bound_independent.py'
    delivered = STAGE / NEW[2]
    assert sha(independent) == sha(delivered)
    receipt['independent_geometry_test_delivery'] = dict(
        author='startup_preheat_review', source_path=str(independent),
        installed_relative_path=NEW[2], sha256=sha(delivered),
        test_cases=43, validation='Owned by independent reviewer; formal combined receipt binds this identical source.')
    (STAGE / 'delivery_manifest.json').write_text(json.dumps(receipt, indent=2, sort_keys=True)+'\n')
    (OUT / 'delivery_receipt.json').write_text(json.dumps(receipt, indent=2, sort_keys=True)+'\n')
    print(json.dumps(dict(passed=True,manifest=str(STAGE/'delivery_manifest.json'),
        manifest_sha256=sha(STAGE/'delivery_manifest.json'),receipt=str(OUT/'delivery_receipt.json'),
        production_sha256=receipt['production_sha256'],tests=receipt['tests']),indent=2))


if __name__ == '__main__':
    main()
