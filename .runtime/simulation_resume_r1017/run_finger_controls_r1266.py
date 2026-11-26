"""Freeze four finite physical controls, then run their one isolated owner."""
import json
from pathlib import Path
import sys
import time

W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert time.time()+90 < json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec']
manifest=C/'source_manifest_r1263.json';checks_ref=reference(C/'finger_policy_checks_r1264b/results.json')
checks=json.loads(Path(checks_ref['path']).read_bytes())
assert checks['all_passed'] and checks['exact_collected_test_coverage'] and checks['source_manifest']==reference(manifest)
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
prior=C/'finger_response_r1261/results.json';d=json.loads(prior.read_bytes())
assert d['diagnostic_complete'] and d['baseline_reproduced'] and d['cases'][0]['baseline_matched_steps']==131
plan=C/'finger_policy_controls_plan_r1265';s,b=_storage(plan,'ssd');plan.mkdir()
load=resources();assert 4 in load['affinity'] and load['memory']['MemAvailable']>1024**3
cases=[dict(name='W_withheld_box28_yaw5_open45',initialization='synthetic_heldout',expected_loaded=True),
       dict(name='N_no_actuation_open50',initialization='recorded_snapshot',expected_loaded=False),
       dict(name='N_displaced_target_y010',initialization='synthetic_displaced',expected_loaded=False),
       dict(name='P_original_positive',initialization='recorded_snapshot',expected_loaded=True)]
criteria=dict(schema=1,kind='finite_closure_policy_controls',prepared=True,
    original_diagnostic_plan=reference(C/'finger_response_plan_r1259/criteria.json'),
    policy_plan=reference(C/'finger_policy_plan_r1262/criteria.json'),
    partial_and_priority_addendum=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json'),
    preceding_diagnostic=reference(prior),source_manifest=reference(manifest),candidate_checks=checks_ref,
    source=reference(W/'simulation_validation/finger_policy_controls.py'),cases=cases,
    max_cases=4,max_steps_per_case=1000,max_total_steps=4000,max_wall_sec=60,case_horizon_sec=2.,
    outer_wall_sec=75,outer_sealing_reserve_sec=15,physics_timestep_sec=.002,cpu_affinity=[4],resources=load,
    heldout=dict(object_local_gripped_axis=1,source_halfsize_m=.015,new_halfsize_m=.014,
        object_world_z_yaw_delta_deg=5.,initial_aperture_m=.045,
        initialization='synthetic; not historical; finger and free-object velocity/warmstart explicitly initialized',
        object_mass_inertia_friction_and_arm_model_unchanged=True),
    command='unchanged .8s Noetic quintic, original 50Hz phase and original SDK codec',
    controlled_no_actuation='actual ctrl held open; no feedback/command ACK fabricated',
    controlled_no_contact='object initialized 0.10m along world+y; no post-initialization qpos changes',
    required_observations='positive/withheld require actual independent loaded opposed geometry; negatives never loaded; repeat all131 original positive trace samples',
    static_1mm_measurements_retained=True,all_other_physical_guards_hard=True,
    endpoint_issued=False,simulation_phase_success=None,model_qualification=False,complete_task_trials=0,
    hardware_connected=False,lift_tested=False,automatic_retry=False,
    timed_pause_request=reference(C/'deadline_r1236/request.json'),storage_binding=b,launcher=reference(__file__))
write_new(plan/'criteria.json',criteria);s.validate(plan,expected=b)
result=run_isolated(C/'finger_policy_controls_r1266',manifest,
    ['-m','simulation_validation.finger_policy_controls','--criteria',str(plan/'criteria.json')],
    backend='ssd',cpus=[4],timeout_sec=75)
print(json.dumps(result,ensure_ascii=False))
out=json.loads((C/'finger_policy_controls_r1266/results.json').read_bytes())
assert result['passed'] and out['diagnostic_complete'] and out['physical_control_expectations_met']
assert out['baseline_reproduced'] and out['total_physical_steps']==4000
