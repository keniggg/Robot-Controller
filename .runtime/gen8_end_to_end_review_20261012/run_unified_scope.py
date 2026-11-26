#!/usr/bin/env python3
"""Explicit offline combined verification, run only after candidate freezes."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
STAGE = W/'.runtime/gen8_distance_bound_side_views_20261012'
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/'
           'full_latest_frozen_no_skin_20261012T021050Z/gen8_analysis') / os.environ.get(
               'GEN8_REVIEW_OUTPUT_NAME', 'end_to_end_stage_verification')
MODE_NAMES = '''test_launcher_selection_commit test_gen7_contact_yield_completed_budget
test_contact_search_yield test_contact_search_yield_remote test_contact_search_yield_accept
test_contact_search_yield_reached_gain test_contact_search_yield_receipts
test_gen16_recorded_contact_search_yield test_gen17_wire_selection_yield
test_silhouette_observation_coverage test_observe_return_visual
test_observation_information_scheduler test_observation_comparison_review
test_observation_schedule_wrapper_handoff test_observation_variant_local_reuse
test_observation_distance_preferences test_supplement_preview_audit_handoff
test_observe_return_supplement_remote test_observe_return_supplement_task
test_supplement_measurement_admission test_supplement_measurement_preparation
test_supplement_measurement_remote_admission test_observe_return_transaction
test_observe_return_session_handoff_concurrency test_station_planning_handoff
test_observation_measurement_task_boundaries test_observation_measurement_unknown
test_observation_measurement_remote test_observation_compensation_action_lease
test_near_field_exact_deadline test_unknown_cross_phase_frame_lifetime'''.split()
SUPER_NAMES = '''test_observation_information_comparison test_observation_distance_search
test_contact_precheck_phase_cancellation test_contact_pregrasp_compute_guard
test_observation_branch_hint test_observation_view_gateway
test_observation_tracking_contract test_observation_following_support'''.split()
scope = [STAGE/'src/alicia_grasp_modes/tests'/f'{name}.py' for name in MODE_NAMES]
scope += [STAGE/'src/alicia_flexible_grasp_supervisor/tests'/f'{name}.py' for name in SUPER_NAMES]
scope += [W/'.runtime/gen6_runner_prewarm_20261012/tests/test_runner_prewarm.py',
          W/'.runtime/gen6_runner_prewarm_20261012/tests/test_gen6_initial_template_late_start.py',
          W/'.runtime/gen8_end_to_end_review_20261012/test_candidate_imports.py']
scope += [Path(p) for p in sys.argv[1:]]
assert all(p.is_file() for p in scope), [str(p) for p in scope if not p.is_file()]
imports = [STAGE/'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py',
           STAGE/'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
           STAGE/'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py']
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
expected = {str(p.resolve()):sha(p) for p in imports}
env = os.environ.copy()
env.update(PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',OPENBLAS_NUM_THREADS='1',
           OMP_NUM_THREADS='1',ROS_MASTER_URI='http://127.0.0.1:9',
           GEN6_TEST_WORKTREE=str(STAGE),
           GEN10_TEST_LAUNCHER=str(W/'.runtime/run_reboot_realigned_grasp_20261010.py'),
           GEN8_REVIEW_EXPECTED_IMPORTS=json.dumps(expected))
env['ROS_PACKAGE_PATH'] = str(STAGE/'src')+':'+env.get('ROS_PACKAGE_PATH','')
env['PYTHONPATH'] = ':'.join(str(STAGE/path) for path in [
    'src/alicia_grasp_modes/src','src/alicia_flexible_grasp_supervisor/src',
    'src/alicia_grasp_modes/tests','src/alicia_flexible_grasp_supervisor/tests'])+':'+env.get('PYTHONPATH','')
OUT.mkdir(exist_ok=True)
command = ['/usr/bin/python3','-m','pytest','-q','-p','no:cacheprovider',
           '--junitxml='+str(OUT/'pytest.xml')]+list(map(str,scope))
if os.environ.get('GEN8_REVIEW_RESIDUAL_ONLY') == '1':
    command = command[:7] + [
        str(STAGE/'src/alicia_flexible_grasp_supervisor/tests/test_observation_following_support.py')
            +'::test_closed_bag_replay_rejects_failed_branch_and_has_a_passing_alternative',
        str(W/'.runtime/gen8_end_to_end_review_20261012/test_candidate_imports.py')]
record = dict(command=command, scope_sha256={str(p):sha(p) for p in scope},
              expected_imports_sha256=expected, ROS_MASTER_URI=env['ROS_MASTER_URI'],
              no_real_ros_calls=True, source_scope='staged candidate; existing frozen GEN6 prewarm helper')
(OUT/'command.json').write_text(json.dumps(record,indent=2)+'\n')
with (OUT/'pytest.log').open('w') as stream:
    result = subprocess.run(command,env=env,cwd=str(W),stdout=stream,stderr=subprocess.STDOUT,timeout=180)
root = ET.parse(str(OUT/'pytest.xml')).getroot()
suites = list(root.iter('testsuite'))
record.update(exit_code=result.returncode,counts={name:sum(int(s.attrib.get(name,0)) for s in suites)
    for name in ('tests','failures','errors','skipped')},
    production_import_hashes_unchanged=all(sha(Path(p))==v for p,v in expected.items()),
    log_sha256=sha(OUT/'pytest.log'),xml_sha256=sha(OUT/'pytest.xml'))
(OUT/'result.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:record[k] for k in ('exit_code','counts','production_import_hashes_unchanged')}))
sys.exit(result.returncode)
