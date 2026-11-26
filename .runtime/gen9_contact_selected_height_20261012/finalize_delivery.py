#!/usr/bin/env python3
"""Seal only the reviewed candidate files and already completed offline evidence."""
from pathlib import Path
import difflib
import hashlib
import json
import xml.etree.ElementTree as ET

STAGE = Path(__file__).resolve().parent
WORK = STAGE.parent.parent
SESSION = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def evidence(path):
    assert path.is_file()
    return {'path': str(path), 'sha256': sha(path)}


def pytest_result(directory):
    root = ET.parse(directory / 'pytest.xml').getroot()
    suites = [root] if root.tag == 'testsuite' else list(root.findall('testsuite'))
    summary = {name: sum(int(s.attrib.get(name, 0)) for s in suites)
               for name in ('tests', 'failures', 'errors', 'skipped')}
    assert summary['tests'] > 0 and not any(summary[k] for k in ('failures', 'errors', 'skipped'))
    return dict(summary=summary, xml=evidence(directory / 'pytest.xml'), log=evidence(directory / 'pytest.log'))


files = [
    ('src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py', 'production'),
    ('src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py', 'production'),
    ('src/alicia_flexible_grasp_supervisor/tests/test_contact_height_window_proposals.py', 'test'),
    ('src/alicia_flexible_grasp_supervisor/tests/test_selected_contact_height_recipe.py', 'test'),
    ('src/alicia_flexible_grasp_supervisor/tests/test_gen9_height_three_build_independent.py', 'test'),
]
assert not (STAGE / 'delivery_manifest.json').exists(), 'Delivery is immutable once sealed'
rows, patch_parts = [], []
for relative, kind in files:
    base, candidate = WORK / relative, STAGE / relative
    assert candidate.is_file()
    rows.append(dict(path=relative, destination=relative, kind=kind,
                     base_sha256=sha(base) if base.exists() else None,
                     candidate_sha256=sha(candidate)))
    patch_parts.extend(difflib.unified_diff(
        base.read_text().splitlines(True) if base.exists() else [], candidate.read_text().splitlines(True),
        fromfile='a/' + relative if base.exists() else '/dev/null', tofile='b/' + relative))
baseline = json.loads((STAGE / 'baseline_sha256.json').read_text())
assert rows[0]['base_sha256'] == baseline[rows[0]['path']]
assert rows[0]['candidate_sha256'] == 'df7e874b3ce491d18f785773df81df5f86357e3a493db0b02d97892f567d137a'
assert rows[1]['base_sha256'] == baseline[rows[1]['path']]
assert rows[1]['candidate_sha256'] == '97816333efd6772b96f61cf0c6a25c2b9b69c09ea3fd2254fab07608e23bc9da'
(STAGE / 'delivery.patch').write_text(''.join(patch_parts))
independent = json.loads((SESSION / 'verification/gen9_selected_height_independent_review_tests/result.json').read_text())
scope = json.loads((SESSION / 'verification/gen9_selected_height_stage_r2/imports.json').read_text())['test_scope']
assert independent['returncode'] == 0 and independent['source_unchanged'] and independent['test_sources_unchanged']
for item in independent['tests_sha256']:
    if item not in scope:
        scope.append(item)
for item in json.loads((SESSION / 'verification/gen9_selected_height_mro_final_r3/imports.json').read_text())['test_scope']:
    if item not in scope:
        scope.append(item)
if files[-1][0] not in scope:
    scope.append(files[-1][0])
assert all(not Path(p).is_absolute() and (STAGE / p).is_file() for p in scope)
manifest = dict(schema=1, passed=True, installed=False, production_unchanged=True,
    stage=str(STAGE), candidate_root=str(STAGE), files=rows,
    changed_files_baseline_sha256={r['path']: r['base_sha256'] for r in rows},
    source_sha256={r['path']: r['candidate_sha256'] for r in rows},
    behavior='Prefer a previously selected bounded height geometry recipe only within its exact original request and family; repeat original geometry and fresh full sequence checks, with unchanged deadlines and at most the original four candidate checks.',
    design=evidence(STAGE / 'DESIGN.md'), patch=evidence(STAGE / 'delivery.patch'),
    test_scope=scope,
    validation={
        'owner_stage': pytest_result(SESSION / 'verification/gen9_selected_height_stage_r2'),
        'independent_boundary_and_existing': evidence(SESSION / 'verification/gen9_selected_height_independent_review_tests/result.json'),
        'final_mro_yield_handoff': pytest_result(SESSION / 'verification/gen9_selected_height_mro_final_r3'),
        'final_mro_imports': evidence(SESSION / 'verification/gen9_selected_height_mro_final_r3/imports.json'),
        'independent_three_build': pytest_result(SESSION / 'verification/gen9_height_three_build_candidate_r2'),
        'independent_three_build_imports': evidence(SESSION / 'verification/gen9_height_three_build_candidate_r2/imports.json'),
        'original_baseline_counterexample': evidence(SESSION / 'verification/gen9_height_three_build_baseline_r2/pytest.xml'),
        'initial_collection_error_preserved': evidence(SESSION / 'verification/gen9_selected_height_stage_r1/pytest.xml'),
        'installed_test_path_collection_error_preserved': evidence(SESSION / 'verification/gen9_selected_height_mro_final/pytest.xml'),
        'old_base_import_environment_failure_preserved': evidence(SESSION / 'verification/gen9_selected_height_mro_final_r2/pytest.xml'),
    },
    scope_limits=[
        'Recipe only; no strict precheck result, trajectory or execution authority is reused.',
        'Original source/feedback/epoch/phase/configuration and scene checks remain.',
        'Original four-check finite set, deadlines, iterations, collision sampling and margins remain.',
        'Original MuJoCo close/hold gate, force, mass and lift policy remain unchanged.',
        'No ROS action, physical motion, temperature query, installation or physical success claim.',
    ],
    evidence={
        'rebuild': evidence(SESSION / 'gen9_analysis/height_margin_rebuild/result.json'),
        'termination': evidence(SESSION / 'gen9_analysis/termination_and_fk_second_view_review.json'),
        'original_simulation_gate': evidence(SESSION / 'gen9_analysis/current_original_simulation_gate/result.json'),
        'budget_and_recipe_analysis': evidence(SESSION / 'gen9_analysis/selected_height_recipe/report.json'),
    },
    performance_limit='Avoids repeating a known rejected family; measured historical intervals and synthetic replay do not guarantee live timing or physical grasp success.')
(STAGE / 'delivery_manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True) + '\n')
print(json.dumps({'manifest': str(STAGE / 'delivery_manifest.json'), 'sha256': sha(STAGE / 'delivery_manifest.json'), 'file_count': len(rows), 'test_scope_count': len(scope)}))
