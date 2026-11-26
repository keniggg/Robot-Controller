import json,sys,time,shutil,ast,hashlib,inspect
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'quiesce_idle_drain_plan_r1218';P=C/'link_r1211/experiments/gpu_render_task_r1213/physics'
assert json.loads((C/'runtime_review_r1214/results.json').read_bytes())['cleanup_complete']
f=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py';source=f.read_text();cl=next(n for n in ast.parse(source).body if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease');method=next(n for n in cl.body if isinstance(n,ast.FunctionDef) and n.name=='quiesce');code=''.join(inspect.getblock(source.splitlines(True)[method.lineno-1:]))
s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),previous_run=reference(C/'runtime_review_r1214/results.json'),previous_worker=reference(P/'worker_results.json'),actual_original_publications=reference(P/'production_graph/results.json'),source_manifest=reference(C/'source_manifest_r1207c.json'),original_source=reference(f),original_quiesce_callable_sha256=hashlib.sha256(code.encode()).hexdigest(),
 first_failure='PHYSICAL_QUIESCE_TERMINAL_REQUIRED after prior successful QUIESCE; both ACTIVE_IDLE with terminal true but same-word keepalive pending receipt',
 only_new_factor='instance-only isolated quiesce narrow ACTIVE_IDLE terminal branch waits for original pending_complete and stationary feedback',
 default_enabled=False,flag='--quiesce-idle-drain-candidate',qualified_phase_required=True,virtual_execution_required=True,task_clock='physics',drain_budget_ns=100000000,
 entry='both states ACTIVE_IDLE and goal_terminal, original source/binding validation passes, original four-item ready condition not yet satisfied',
 loop='query original endpoints; exact lease/contract/model/template/action identity and original deadlines locked; source time monotonic; reject changed phases/identity/stale/invalid; return only same-query original ready predicates within cap',
 preserve=['all other original quiesce branches','original native predicates','original success gates in bind_next_goal/release_prepare','original task/lease/episode/outer absolute deadlines','actual SDK callbacks and keepalives','physical checks and parameters','source timestamps and command bytes'],
 keepalive_suppression_added=False,native_changes=False,arm_or_quiesce_operation_retry=False,host_watchdogs_unchanged=True,physical_step_advancement_in_candidate=False,
 controls=['baseline reproduces recorded predicate with terminal already true','real typed same-word SDK callback drain passes','missing callback bounded timeout','deadline near boundary remains bounded','query returning after cap rejects','false terminal remains original rejection','mixed phases remains original rejection','fault/stale/future states reject','owner/epoch/binding/goal/action/contract changes reject','failed terminal remains rejected by release_prepare and bind_next_goal','ready idle no wait','original executing branch unchanged','default off and scope enforcement'],
 maximum_complete_task_entries=1,full_task_only_after_targeted_checks=True,automatic_retry=False,no_scene_search=True,speed_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),fault_configuration=reference(C/'transient_depth_speed_plan_r1181/fault.json'),hardware_connected=False,lift_tested=False,production_source_read_only=True,storage_binding=b))
for n in ('r1213_quiesce_consumer.md','r1213_quiesce_producer.md'):
 p=Path('/tmp')/n
 if p.exists():shutil.copyfile(p,out/n)
s.validate(out,expected=b);print(str(out))
