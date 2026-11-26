"""Preparation only: copy reviewed host helpers into this staging directory."""
import ast
import difflib
import hashlib
import json
from pathlib import Path

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D=Path(__file__).resolve().parent
FILES={
 'affinity_trial_support_r1524.py':'thread_switch_trial_support_r1550.py',
 'prepare_affinity_absolute_budget_r1524.py':'prepare_thread_switch_absolute_budget_r1550.py',
 'prepare_affinity_full_r1525.py':'prepare_thread_switch_full_r1550.py',
 'manual_pause_affinity_template_r1525.py':'manual_pause_thread_switch_template_r1550.py',
 'launch_affinity_full_r1527.py':'launch_thread_switch_full_r1551.py',
 'preflight_affinity_full_r1524.py':'preflight_thread_switch_full_r1550.py',
 'review_affinity_full_r1531.py':'review_thread_switch_full_r1555.py',
 'load_affinity_full_r1532.py':'load_thread_switch_full_r1556.py',
}
NAMES={a[:-3]:b[:-3] for a,b in FILES.items()}
NAMES.update({
 'manual_pause_affinity_r1525':'manual_pause_thread_switch_r1550',
 'affinity_absolute_budget_plan_r1524':'thread_switch_absolute_budget_plan_r1550',
 'affinity_full_plan_r1525':'thread_switch_full_plan_r1550',
 'affinity_full_r1527':'thread_switch_full_r1551',
 'affinity_full_r1530':'thread_switch_full_r1554',
 'affinity-full-r1530':'thread-switch-full-r1554',
 'affinity-load-r1532':'thread-switch-load-r1556',
 'simulation-render-data-r1529':'simulation-render-data-r1553',
 'link_r1528':'link_r1552','render_task_r1529':'render_task_r1553',
 'performance_r1532':'performance_r1556','runtime_review_r1531':'runtime_review_r1555',
 'pause_r1525':'pause_r1550',
})
def once(text,old,new):
 assert text.count(old)==1,(old[:150],text.count(old))
 return text.replace(old,new)
def ref(path):
 path=Path(path).resolve();return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
texts={}
for old,new in FILES.items():
 t=(B/old).read_text()
 for a,b in sorted(NAMES.items(),key=lambda x:-len(x[0])):t=t.replace(a,b)
 texts[new]=t

n=FILES['affinity_trial_support_r1524.py'];t=texts[n]
t=once(t,"RETAINED_CAPACITY=C/'rgb_valid_caller_absolute_budget_plan_r1505/criteria.json'", "RETAINED_CAPACITY=C/'affinity_absolute_budget_plan_r1524/criteria.json'")
# The1520 source transition retains its historical1518 baseline, unaltered.
t=t.replace('qualification_execution_manifest=reference(SOURCE),qualification_reexecuted=True,\n        fresh_qualification_case_count=7,retained_qualification_case_count=0,',
 'qualification_execution_manifest=reference(SOURCE),qualification_reexecuted=False,\n        fresh_qualification_case_count=0,retained_qualification_case_count=7,')
texts[n]=t

n=FILES['prepare_affinity_absolute_budget_r1524.py'];t=texts[n]
t=t.replace("runtime_review_r1518/results.json","runtime_review_r1531/results.json")
t=t.replace('affinity_policy_separately_declared=True','thread_switch_parameter_separately_declared=True')
texts[n]=t

for old in ('prepare_affinity_full_r1525.py','launch_affinity_full_r1527.py'):
 n=FILES[old];t=texts[n]
 t=t.replace("CONTROL_SOURCE=C/'source_manifest_r1506.json'","CONTROL_SOURCE=C/'source_manifest_r1521.json'")
 t=t.replace("runtime_review_r1518/results.json","runtime_review_r1531/results.json")
 t=t.replace("previous_doc['arm_review_correction']['original_review']==reference(C/'runtime_review_r1511/results.json')",
     "previous_doc['arm_write_barrier']['actual_same_control_owner_steps_verified'] is True")
 t=t.replace("previous['arm_review_correction']['original_review']==reference(C/'runtime_review_r1511/results.json')",
     "previous['arm_write_barrier']['actual_same_control_owner_steps_verified'] is True")
 t=t.replace('qualification_reexecuted=True','qualification_reexecuted=False').replace('fresh_qualification_case_count=7','fresh_qualification_case_count=0').replace('retained_qualification_case_count=0','retained_qualification_case_count=7').replace('qualification_sources_unchanged=False','qualification_sources_unchanged=True')
 texts[n]=t

n=FILES['prepare_affinity_full_r1525.py'];t=texts[n]
line=next(x for x in t.splitlines() if x.startswith('FACTOR='))
t=once(t,line,"FACTOR='graph_thread_switch_ms1_to0.1_only; source1521 and qualified1523 unchanged; buffered reader candidate excluded; same CPU/scene/model/speed/clocks/algorithm/deadlines'")
# An explicit root selection prevents preparing this option from starting a second contrast.
t=once(t,'prerequisites=prerequisite_records()',"import argparse\nselection=argparse.ArgumentParser(description=__doc__)\nselection.add_argument('--selected-single-factor',choices=('graph_thread_switch_ms_0p1_only',),required=True)\nselection.parse_args()\ncontinuation=reference(C/'continue_r1539/authorization.json')\nassert continuation['sha256']=='5fb79ff6d198df55af801b830856681153bc84be340be0e158696c412ac64b73'\nprerequisites=prerequisite_records()")
t=t.replace("C/'production_full_chain_plan_r1406/criteria.json'", "C/'affinity_full_plan_r1525/criteria.json'")
t=t.replace("C/'production_full_chain_plan_r1406/runtime_criteria.json'", "C/'affinity_full_plan_r1525/runtime_criteria.json'")
t=t.replace('master.update(cases=[case],','master.update(continuation=continuation,selected_single_factor=\'graph_thread_switch_ms_0p1_only\',\n    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=1.,\n    cases=[case],')
t=t.replace('runtime.update(created_utc_ns=time.time_ns(),','runtime.update(continuation=continuation,selected_single_factor=\'graph_thread_switch_ms_0p1_only\',\n    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=1.,\n    created_utc_ns=time.time_ns(),')
t=t.replace("observation_difference='thread affinity/starttime sampling and directional-worker role classification added to existing two-second sampler; no pure causal wall-speedup claim'", "observation_difference='same bounded two-second affinity sampler/helper as1530; separate closure/diagnostic/performance outcomes'")
texts[n]=t

n=FILES['launch_affinity_full_r1527.py'];t=texts[n]
t=once(t,"old_ref=reference(C/'rgb_valid_caller_full_r1507/criteria.json')","old_ref=reference(C/'affinity_full_r1527/criteria.json')")
t=once(t,"assert old['phase_qualification']==reference(C/'production_candidate_requalification_r1400/qualification/accepted_phase_qualification.json')", "assert old['phase_qualification']==reference(qualification)")
t=once(t,"normalized_old=list(old['argv']);normalized_new=list(argv)","assert master['selected_single_factor']==runtime['selected_single_factor']=='graph_thread_switch_ms_0p1_only'\nassert master['buffered_reader_candidate_enabled'] is runtime['buffered_reader_candidate_enabled'] is False\nassert master['continuation']==runtime['continuation']==reference(C/'continue_r1539/authorization.json')\nassert argv.count('--graph-thread-switch-ms')==1 and argv[argv.index('--graph-thread-switch-ms')+1]=='1'\nargv[argv.index('--graph-thread-switch-ms')+1]='0.1'\nnormalized_old=list(old['argv']);normalized_new=list(argv)")
t=once(t,"('--output','--source-manifest','--gpu-inference-channel','--render-session','--closure-phase-qualification')", "('--output','--source-manifest','--gpu-inference-channel','--render-session','--closure-phase-qualification','--graph-thread-switch-ms')")
t=t.replace('launch_doc.update(argv=argv,','launch_doc.update(continuation=master[\'continuation\'],selected_single_factor=master[\'selected_single_factor\'],\n    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=1.,argv=argv,')
texts[n]=t

n=FILES['review_affinity_full_r1531.py'];t=texts[n]
t=t.replace("CONTROL_SOURCE = C/'source_manifest_r1506.json'","CONTROL_SOURCE = C/'source_manifest_r1521.json'")
t=t.replace("runtime_review_r1518/results.json","runtime_review_r1531/results.json")
t=once(t,"or previous['arm_review_correction']['original_review']!=reference(C/'runtime_review_r1511/results.json')", "or previous['arm_write_barrier']['actual_same_control_owner_steps_verified'] is not True")
t=t.replace('actual1510','actual1530').replace('protected1518','retained1531')
t=t.replace("active_record.get('qualification_reexecuted') is True", "active_record.get('qualification_reexecuted') is False").replace("active_record.get('fresh_qualification_case_count')==7", "active_record.get('fresh_qualification_case_count')==0").replace("active_record.get('retained_qualification_case_count')==0", "active_record.get('retained_qualification_case_count')==7")
t=t.replace('fresh_case_count=7,retained_qualification_case_count=0,qualification_reexecuted=True','fresh_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False')
# Keep all32 original predicates. The new selected-factor custody is independent.
anchor="        # CPU startup binding and descriptive sampling are separate from original30/diagnostic acceptance."
t=once(t,anchor,"""        # Parameter-only contrast custody; never turns diagnostic/performance into physical success.
        try:
            def schedule_read(relative):
                return json.loads(checked_path(reference(P/relative)).read_bytes())
            schedule=schedule_read('production_graph_process/thread_schedule.json')
            schedule_runtime=schedule_read('production_graph_process/runtime.json')
            schedule_config=schedule_read('production_graph_process/configuration.json')
            schedule_affinity=schedule_read('production_graph_process/cpu_affinity.json')
            schedule_pid=schedule_runtime['pid']
            if type(schedule_pid) is not int or schedule_pid<=0:
                raise ValueError('actual graph PID invalid')
            schedule_audit=schedule_read('imports.'+str(schedule_pid)+'.json')
            schedule_source=reference(W/'simulation_validation/graph_thread_schedule.py')
            bound_schedule=[item for item in schedule_audit['sources'] if item['path']==schedule_source['path']]
            if not (schedule['pid']==schedule_affinity['pid']==schedule_audit['pid']==schedule_pid
                and schedule_affinity['role']=='graph' and schedule_config['graph_thread_switch_ms']==.1
                and schedule_audit['complete'] is True and not schedule_audit['violations']
                and len(bound_schedule)==1 and bound_schedule[0]['category']=='project'
                and bound_schedule[0]['sha256']==bound_schedule[0]['expected_sha256']==schedule_source['sha256']
                ==json.loads(MANIFEST.read_bytes())['canonical_source_sha256'][schedule_source['path']]):
                raise ValueError('actual graph scheduling module/config/PID binding differs')
            master=json.loads(checked_path(reference(MASTER_PATH)).read_bytes())
            launch=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
            if not (master['selected_single_factor']==launch['selected_single_factor']=='graph_thread_switch_ms_0p1_only'
                and master['buffered_reader_candidate_enabled'] is launch['buffered_reader_candidate_enabled'] is False
                and master['continuation']==launch['continuation']==reference(C/'continue_r1539/authorization.json')
                and schedule['requested_ms']==.1 and type(schedule['actual_sec']) in (int,float)
                and abs(schedule['actual_sec']-.0001)<=1e-12
                and schedule['scope']=='this isolated graph interpreter only'
                and all(schedule[k] is False for k in ('clock_functions_changed','physics_timestep_changed',
                    'original_deadlines_changed','asynchronous_commit','actual_os_scheduling_guaranteed'))):
                raise ValueError('actual isolated graph scheduling factor differs')
            result['thread_switch_contrast']=dict(passed=True,actual_schedule=reference(P/'production_graph_process/thread_schedule.json'),
                actual_graph_import=reference(P/('imports.'+str(schedule_pid)+'.json')),actual_schedule_source=schedule_source,
                interpreter_quantization_tolerance_sec=1e-12,physical_threshold_changed=False,
                previous_review=PREVIOUS_REVIEW_REF,parameter_only=True,buffered_reader_candidate_enabled=False,
                full_task_speedup_claimed=False,real_time_performance_accepted=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['thread_switch_contrast']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                original30_acceptance_unchanged=True,full_task_speedup_claimed=False)
"""+anchor)
texts[n]=t

n=FILES['preflight_affinity_full_r1524.py'];t=texts[n]
t=once(t,"actual_original=module.C/'runtime_review_r1511/reviewer.py'", "actual_original=module.C/'runtime_review_r1531/reviewer.py'")
texts[n]=t

patch=''
for old,new in FILES.items():
 ast.parse(texts[new]);(D/new).write_text(texts[new])
 patch+=''.join(difflib.unified_diff((B/old).read_text().splitlines(True),texts[new].splitlines(True),fromfile=str(B/old),tofile=str(B/new)))
(D/'helpers.patch').write_text(patch)
def predicates(raw):
 return {n.args[0].value:ast.dump(n.args[1],include_attributes=False) for n in ast.walk(ast.parse(raw)) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check' and len(n.args)>1 and isinstance(n.args[0],ast.Constant) and isinstance(n.args[0].value,str)}
old=predicates((B/'review_affinity_full_r1531.py').read_bytes());new=predicates(texts['review_thread_switch_full_r1555.py']);assert len(old)==len(new)==32 and old==new
data=dict(schema=1,kind='unselected_parameter_only_full_task_option',ready_for_execution=False,
 files=[dict(target=str(B/new),proposal=ref(D/new),retained_template=ref(B/old)) for old,new in FILES.items()],
 source_manifest=ref(C/'source_manifest_r1521.json'),previous_actual_review=ref(C/'runtime_review_r1531/results.json'),
 previous_actual_launch=ref(C/'affinity_full_r1527/criteria.json'),retained_qualification=ref(C/'affinity_requalification_r1523/results.json'),
 continuation=ref(C/'continue_r1539/authorization.json'),resume=ref(C/'resume_r1513/authorization.json'),
 patch=ref(D/'helpers.patch'),generator=ref(__file__),original32_predicate_AST_equal=True,
 selected_factor=dict(graph_thread_switch_ms=[1,.1]),candidate_reader_excluded=True,source_manifest_modified=False,
 required_root_action='independent review and explicit selection before copying or running; mutually exclusive with buffer integration',
 tests_or_helpers_executed=False,services_started=False,physics_started=False)
(D/'DRAFT_PREPARATION.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'draft_preparation':ref(D/'DRAFT_PREPARATION.json'),'physical_started':False}))
