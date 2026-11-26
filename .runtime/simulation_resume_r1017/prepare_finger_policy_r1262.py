"""Declare the dynamic-closing measurement policy before applying it."""
import json
from pathlib import Path
import shutil
import sys
import time

W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
out=C/'finger_policy_plan_r1262';old=C/'source_manifest_r1260.json'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert time.time()+1800 < json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec']
for p,h in json.loads(old.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
diag=json.loads((C/'finger_response_r1261/results.json').read_bytes())
assert diag['diagnostic_complete'] and diag['baseline_reproduced'] and diag['total_physical_steps']==3000
assert json.loads((C/'finger_response_r1261/isolation_result.json').read_bytes())['passed']
assert diag['cases'][0]['baseline_matched_steps']==131
assert all(x['first_1mm_crossing'] is not None and x['first_loaded_contact'] is not None
    and x['final_loaded_geometry_failure'] is None for x in diag['cases'])
proposal=Path('/tmp/r1254_finger_guard_draft')
assert reference(proposal/'candidate.patch')['sha256']=='25afa621f2d3008007255736e36b609678f7cbace67929da430a0803b37c5b41'
s,b=_storage(out,'ssd');out.mkdir();shutil.copytree(proposal,out/'proposal')
refs=[]
for original in sorted(proposal.rglob('*')):
    if original.is_file():
        target=out/'proposal'/original.relative_to(proposal)
        assert reference(original)['sha256']==reference(target)['sha256'];refs.append(reference(target))
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),previous_source_manifest=reference(old),
    previous_failed_task=reference(C/'runtime_review_r1255/results.json'),
    exact_reproduction_and_physical_contrast=reference(C/'finger_response_r1261/results.json'),
    isolation=reference(C/'finger_response_r1261/isolation_result.json'),
    proposed_files=refs,policy='dynamic_closure_measurement_v1',default_policy='strict',
    only_runtime_factor='1mm static finger ctrl-qpos criterion is measured, not an owner-stop predicate, solely during authenticated independent COMPLIANT_CLOSE/HOLDING',
    raw_error_threshold_m=.001,threshold_raised=False,
    strict_exceedance_always_forbids_static_stability_qualification=True,
    required_scope=dict(closure_phase_study=True,closure_phase_qualification=True,virtual_execution=True,
        task_clock='physics',rounds=1,qualify_stability=True,production_graph_config=True),
    physical_model_unchanged=True,source_command_stream_unchanged=True,source_speed_parameters_unchanged=True,
    original_sdk_codec_and_50Hz_cadence_unchanged=True,source_timestamps_unchanged=True,
    original_endpoint_and_loaded_opposed_contact_predicates_unchanged=True,
    preserve_all_other_numeric_range_force_mimic_arm_feedback_geometry_collision_checks=True,
    per_step_error_and_counterfactual_recomputed_from_raw_trace_required=True,
    per_step_phase_reused_for_same_row_world_observer=True,
    required_tests=['scope and strict default negatives','original worker guard-priority execution',
        'original loaded-opposed geometry/force/phase negatives','worker finalization and source clock boundaries'],
    required_finite_physical_controls=['held-out dimensions/pose/opening constructed component',
        'unchanged open control cannot pass loaded closure','displaced target cannot pass loaded closure',
        'original scene positive control'],
    physical_controls_are_not_task_or_model_qualification=True,
    maximum_fresh_complete_task_entries=1,automatic_retry=False,stop_on_first_other_failure=True,
    no_scene_or_path_search=True,scene=reference(C/'rectangular_box_r873/box/world.json'),
    initial_scene=reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json'),
    speed_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),
    input_fault=reference(C/'transient_depth_speed_plan_r1181/fault.json'),
    R5_history_retained=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),
    full_chain_review_must_preserve_existing_26_checks=True,additional_policy_trace_review_required=True,
    hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
    production_source_read_only=True,full_task_success=None,
    timed_pause_request=reference(C/'deadline_r1236/request.json'),storage_binding=b))
s.validate(out,expected=b);print(out)
