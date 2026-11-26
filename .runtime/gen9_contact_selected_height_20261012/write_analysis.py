#!/usr/bin/env python3
from pathlib import Path
import hashlib
import json
import time

W = Path(__file__).resolve().parents[2]
STAGE = Path(__file__).resolve().parent
S = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
OUT = S / 'gen9_analysis/selected_height_recipe'


def evidence(path):
    return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


report = {
    'recorded_ns': time.time_ns(), 'scope': 'offline_code_and_sealed_GEN9_evidence',
    'root_cause': 'The preview builder reconstructed the original runtime family for each consumer, discarding only the selected height geometry; the fresh strict service checks themselves were intentionally retained.',
    'request_id': 40,
    'original_plan_id': 'f0f4ad2595773b3b93d68c10',
    'accepted_height_plan_id': '856d418df04c64491bb1c8cd',
    'height_delta_m': 0.0017375059905585365,
    'accepted_times_ros_sec': [1791808341.288757, 1791808349.074856],
    'repeated_build_observed_interval_sec': 7.786099,
    'interval_is_not_exclusive_rpc_profile': True,
    'second_proposal_existing_prediction_cache_hit': True,
    'original_phase_deadline_ns': 1791808354957432985,
    'simulation_elapsed_sec': 7.605773,
    'simulation_after_phase_deadline_sec': 2.119435,
    'original_close_hold_simulation_gate': 'passed; diagnostic lift failure retained; late result never admits expired phase',
    'budget_findings': {
        'candidate_contact_service': 'min(request.deadline, ROS now + 15 s), paired monotonic deadline, unchanged',
        'outer_phase': 'original 90 s and original publication reserve unchanged',
        'gen4_contact_execution_compute_guard': 'downstream contact-pregrasp execution was not reached; this trial does not validate or falsify its 60 s guard',
    },
    'proposed_change': 'Exact same-request selected geometry recipe is tried first, through all original geometry and fresh precheck gates. Rejected preferred index is skipped during ordinary fallback, preserving the original four-check set.',
    'strict_success_reused': False, 'new_cross_request_cache': False,
    'installed': False, 'production_source_or_hardware_modified': False,
    'physical_grasp_success_claimed': False,
    'evidence': [evidence(S / p) for p in [
        'gen9_analysis/height_margin_rebuild/result.json',
        'gen9_analysis/termination_and_fk_second_view_review.json',
        'gen9_analysis/current_original_simulation_gate/result.json',
        'verification/gen9_selected_height_stage_r2/pytest.xml',
        'verification/gen9_selected_height_independent_review_tests/result.json',
    ]],
    'candidate': evidence(STAGE / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'),
    'baseline': evidence(W / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'),
    'unchanged_candidate_precheck': evidence(W / 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_sequence_precheck.py'),
    'design': evidence(STAGE / 'DESIGN.md'),
}
assert Path('/media/zhuyupei/SanStand').is_mount()
OUT.mkdir(exist_ok=False)
(OUT / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
(OUT / 'report.md').write_bytes((STAGE / 'DESIGN.md').read_bytes())
print(json.dumps(evidence(OUT / 'report.json')))
