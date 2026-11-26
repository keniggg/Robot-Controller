import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'arm_write_barrier_plan_r1206'
s,b=_storage(out,'ssd');out.mkdir()
reports=[]
for name in ['r1201_arm_producer.md','r1201_arm_producer_evidence.json','r1201_arm_predicate.md']:
 p=Path('/tmp')/name
 shutil.copyfile(p,out/name);reports.append(reference(out/name))
P=C/'link_r1199/experiments/gpu_render_task_r1201/physics'
review=json.loads((C/'runtime_review_r1202/results.json').read_bytes());assert review['cleanup_complete']
qref=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json');q=json.loads(Path(qref['path']).read_bytes())
for path,sha in q['binding']['sources'].items():assert reference(path)['sha256']==sha,path
write_new(out/'criteria.json',dict(schema=1,at_utc_ns=time.time_ns(),scope='isolated source-bound ARM transaction scheduling candidate; production read-only',
 user_authorization='Continue isolated supplemental-view through loaded closure; diagnose source/handoff bugs by controlled variables; simulation speed may increase',
 prior_failure=reference(C/'runtime_review_r1202/results.json'),old_source_manifest=reference(C/'source_manifest_r1193.json'),reports=reports,
 actual_worker=reference(P/'worker_results.json'),actual_original_publications=reference(P/'production_graph/results.json'),
 factor='suppress only uncommitted identical stationary optional SDK keepalives during a finite original ARM call lifecycle, including already admitted pending writes; let actual committed callbacks drain',
 opt_in='arm_write_barrier_candidate',default_enabled=False,
 new_drain_budget_sim_sec=.1,drain_bound_by=['original fixed trajectory start','original lease/episode/outer deadline','existing finite host watchdog'],
 original_arm_function_unchanged=True,native_predicates_unchanged=True,no_ack_synthesis=True,no_source_timestamp_edits=True,no_start_or_deadline_extension=True,
 control_owner_step_order_unchanged=True,physics_every_step_checks_unchanged=True,commit_time_recheck_required=True,finally_cleanup_required=True,
 frozen_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),sensor_fault=reference(C/'transient_depth_speed_plan_r1181/fault.json'),
 retained=['2x main speed','scene and seed','original geometry and collision','timestep and physical model','Windows R4 rendering and CUDA','affinity and three per-step RPCs','previous scoped candidates','no lift'],
 fixture_requirements=['baseline same-word write between hardware ARM / driver QUERY and driver ARM reproduces original pending false rejection',
 'candidate covers pending created before entering ARM and before commit','already committed SDK must be delivered through actual original subscriber',
 'candidate original native ARM passes without changing goal/contract bytes or evidence','changed arm or gripper target and nonzero velocity cannot be suppressed',
 'foreign owner/binding/epoch/goal, expired/stale/invalid input, true unconfirmed write and reentry are rejected','all exception paths clear lifecycle'],
 historical_arm_raw_request_replay_claim=False,fixture_must_separate_original_recorded_evidence_from_constructed_request=True,
 maximum_complete_task_entries=1,automatic_parameter_search=False,automatic_retry=False,hardware_connected=False,lift_tested=False,
 unchanged_twin_qualification=qref,qualification_source_count=len(q['binding']['sources']),fresh_qualification_claim=False,
 real_time_performance_accepted=False,storage_binding=b))
s.validate(out,expected=b);print(str(out))
