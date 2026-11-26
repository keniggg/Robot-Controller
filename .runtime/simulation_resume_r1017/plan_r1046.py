import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
checks=C/'handoff_finalize_checks_r1057/results.json'
assert json.loads(checks.read_bytes())['all_passed']
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'runtime_plan_r1046';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
 authorization=reference(C/'resume_r1054/authorization.json'),
 previous_world_failure=reference(C/'task_evidence_r1039b/results.json'),
 barrier_plan=reference(C/'reference_barrier_plan_r1038/criteria.json'),
 sealing_plan=reference(C/'finalization_plan_r1041/criteria.json'),
 component_checks=reference(checks),source_manifest=reference(C/'source_manifest_r1057.json'),
 maximum_complete_task_entries=1,
 physical_chain_factor='explicit isolated SDK write barrier candidate only; prepare/release paired gates hold the existing actual words without optional keepalive writes',
 separate_record_sealing_factor='post-physical fsync progress and independently bounded cleanup; does not authorize or change a physical step',
 prior_actuation_reprobe_candidate_retained=True,
 scene_seed_initial_state_model_speed_controller_every_step_checks_and_noise_unchanged=True,
 task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,
 closing_reserve_sec=60,prior_closing_reserve_sec=10,physical_wall_window_reduced_sec=50,
 automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,
 physical_trial_starts_only_after_fresh_cuda_r3_registration_and_real_inference_roundtrip=True,
 production_source_read_only=True,windows_four_sources_unchanged=True,
 no_pending_render_frame_before_sealing=True,hardware_connected=False,lift_tested=False,
 simulation_phase_success=False,real_time_performance_accepted=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
