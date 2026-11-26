#!/usr/bin/env python3
"""Seal tested source/test artifacts; installation is a separate reviewed step."""
import ast
import difflib
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
SESSION = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
VERIFY = SESSION/'verification'
FILES = (
    'src/alicia_grasp_modes/src/alicia_grasp_modes/reachable_observation_views.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_endpoint_precompute.py',
    'src/alicia_grasp_modes/tests/test_gen8_endpoint_precompute_independent.py',
    'src/alicia_grasp_modes/tests/test_gen8_precompute_gen20_equivalence.py',
    'src/alicia_grasp_modes/tests/fixtures/gen8_reachable_before_precompute.py.txt',
)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validation(xml, log, expected):
    suite = ET.parse(xml).getroot().find('testsuite')
    assert int(suite.attrib['tests']) == expected
    assert all(int(suite.attrib[k]) == 0 for k in ('errors','failures','skipped'))
    return dict(tests=expected, passed=expected, failed=0, errors=0, skipped=0,
        seconds=float(suite.attrib['time']), xml=str(xml), xml_sha256=sha(xml),
        log=str(log), log_sha256=sha(log))


def main():
    baseline = json.loads((STAGE/'base_sha256.json').read_text())
    rows, patch = [], []
    for rel in FILES:
        actual = sha(WORK/rel) if (WORK/rel).exists() else None
        assert actual == baseline.get(rel), rel
        rows.append(dict(path=rel, destination=rel, base_sha256=actual,
            candidate_sha256=sha(STAGE/rel), kind='production' if '/tests/' not in rel else 'test_fixture'))
        before = (WORK/rel).read_text() if actual else ''
        patch.extend(difflib.unified_diff(before.splitlines(keepends=True),(STAGE/rel).read_text().splitlines(keepends=True),
            fromfile='a/'+rel if actual else '/dev/null',tofile='b/'+rel))
    for rel in FILES[2:]:
        original = WORK/'.runtime/gen8_fk_precompute_independent_20261012'/Path(rel).relative_to('src/alicia_grasp_modes/tests')
        assert sha(original) == sha(STAGE/rel)
    def endpoint_ast(path):
        tree=ast.parse(path.read_text())
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='complete_endpoint')
        return ast.dump(node,include_attributes=False)
    before=endpoint_ast(WORK/FILES[0]);after=endpoint_ast(STAGE/FILES[0])
    assert before == after
    bound = validation(VERIFY/'gen8_fk_context_new_boundary/pytest.xml',VERIFY/'gen8_fk_context_new_boundary/pytest.log',64)
    existing = validation(VERIFY/'gen8_fk_context_existing_regression/pytest.xml',VERIFY/'gen8_fk_context_existing_regression/pytest.log',113)
    independent = validation(VERIFY/'gen8_fk_precompute_independent_final.xml',VERIFY/'gen8_fk_precompute_independent_final.log',217)
    scope = json.loads((VERIFY/'gen8_fk_context_existing_regression/imports.json').read_text())['test_scope']
    scope += ['src/alicia_flexible_grasp_supervisor/tests/test_observation_tracking_contract.py',FILES[2],FILES[3]]
    scope=list(dict.fromkeys(scope))
    assert all(not Path(rel).is_absolute() and '..' not in Path(rel).parts for rel in scope)
    result_path=SESSION/'gen8_analysis/fk_context_precompute/result.json'
    result=json.loads(result_path.read_text());assert result['passed']
    patch_path=STAGE/'delivery.patch';patch_path.write_text(''.join(patch))
    delivery=dict(schema=1,passed=True,stage=str(STAGE),candidate_root=str(STAGE),
        installed=False,production_unchanged=True,files=rows,test_scope=scope,
        source_sha256={r['path']:r['candidate_sha256'] for r in rows},
        changed_files_baseline_sha256={r['path']:r['base_sha256'] for r in rows},
        complete_endpoint_ast_unchanged_sha256=hashlib.sha256(before.encode()).hexdigest(),
        validation=dict(existing=existing,new_boundaries=bound,independent_combined=independent,
            overlapping_test_counts_must_not_be_summed=True),
        sealed_equivalence_and_benchmark=dict(path=str(result_path),sha256=sha(result_path)),
        patch=dict(path=str(patch_path),sha256=sha(patch_path)),
        design=dict(path=str(STAGE/'DESIGN.md'),sha256=sha(STAGE/'DESIGN.md')),
        behavior='Compute request-invariant CAD, normalized plane, error box, motion radii and Taylor remainder once for proposal inequalities; retain every variable term and independent final endpoint gate.',
        scope_limits=['No cross-request cache; each invocation constructs its own owned model/CAD/plane/error snapshot.',
            'Preparation consumes the unchanged original two-second cooperative budget.',
            'Original 96 maxiter, all 24 CAD corners, all error terms, margins, full endpoint gates and downstream path gates remain unchanged.',
            'No physical action, live ROS service call, automatic lift, temperature query or hardware-success claim.'],
        baseline_known_failures=[dict(file='src/alicia_grasp_modes/tests/test_observation_prism_centre_preference.py',
            included_in_passed_scope=False,
            explanation='Original and candidate separately reproduce the same obsolete near-boundary numeric expectation and historical-error-transform assertion. Replaced for this patch validation by complete controlled-clock original/candidate GEN20 result equivalence, not by changing production gates or budgets.',
            independent_review_records_original_and_candidate_evidence=True)],
        performance_limit='Offline speedup and three bounded replays do not guarantee hard real-time behavior under all live load.')
    path=STAGE/'delivery_manifest.json';path.write_text(json.dumps(delivery,indent=2,sort_keys=True)+'\n')
    out=VERIFY/'gen8_fk_context_delivery';out.mkdir(exist_ok=True)
    (out/'delivery_manifest.json').write_bytes(path.read_bytes())
    print(json.dumps(dict(passed=True,delivery=str(path),sha256=sha(path),files=len(rows),test_files=len(scope)),indent=2))


if __name__ == '__main__':
    main()
