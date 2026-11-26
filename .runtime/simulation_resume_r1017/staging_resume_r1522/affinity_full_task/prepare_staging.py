"""Development-only byte transformation; writes this staging directory only."""
from pathlib import Path
import ast
import difflib
import hashlib
import json

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
D=Path(__file__).parent
FILES={
 'caller_trial_support_r1505.py':'affinity_trial_support_r1524.py',
 'prepare_rgb_valid_caller_absolute_budget_r1505.py':'prepare_affinity_absolute_budget_r1524.py',
 'prepare_rgb_valid_caller_full_r1505.py':'prepare_affinity_full_r1525.py',
 'manual_pause_rgb_valid_caller_template_r1505.py':'manual_pause_affinity_template_r1525.py',
 'launch_rgb_valid_caller_full_r1507.py':'launch_affinity_full_r1527.py',
 'preflight_rgb_valid_caller_full_r1511.py':'preflight_affinity_full_r1524.py',
 'review_rgb_valid_caller_full_r1511.py':'review_affinity_full_r1531.py',
 'load_rgb_valid_caller_full_r1512.py':'load_affinity_full_r1532.py',
}
NAMES={old[:-3]:new[:-3] for old,new in FILES.items()}
NAMES.update({
 'manual_pause_rgb_valid_caller_r1505':'manual_pause_affinity_r1525',
 'rgb_valid_caller_absolute_budget_plan_r1505':'affinity_absolute_budget_plan_r1524',
 'rgb_valid_caller_full_plan_r1505':'affinity_full_plan_r1525',
 'rgb_valid_caller_full_r1507':'affinity_full_r1527',
 'rgb_valid_caller_full_r1510':'affinity_full_r1530',
 'rgb-valid-caller-full-r1510':'affinity-full-r1530',
 'rgb-valid-caller-load-r1512':'affinity-load-r1532',
 'simulation-render-data-r1509':'simulation-render-data-r1529',
 'link_r1508':'link_r1528','render_task_r1509':'render_task_r1529',
 'performance_r1512':'performance_r1532','runtime_review_r1511':'runtime_review_r1531',
 'source_manifest_r1506.json':'source_manifest_r1521.json',
 'pause_r1505':'pause_r1525',
})

def once(text,old,new,count=1):
    assert text.count(old)==count,(old[:100],text.count(old),count)
    return text.replace(old,new)

def function(text,name,new):
    tree=ast.parse(text);node=next(n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name==name)
    lines=text.splitlines(True)
    return ''.join(lines[:node.lineno-1])+new.rstrip()+'\n'+''.join(lines[node.end_lineno:])

texts={}
for old,new in FILES.items():
    t=(B/old).read_text()
    for a,b in sorted(NAMES.items(),key=lambda x:-len(x[0])):t=t.replace(a,b)
    texts[new]=t

# Shared custody: old caller/codec checks keep their executed manifests.
n='affinity_trial_support_r1524.py';t=texts[n]
t=once(t,"SOURCE=C/'source_manifest_r1521.json'", "SOURCE=C/'source_manifest_r1521.json'\nCALLER_SOURCE=C/'source_manifest_r1506.json'\nAFFINITY_PLAN=C/'affinity_plan_r1520/criteria.json'\nAFFINITY_CHECKS=C/'affinity_checks_r1522/results.json'")
t=once(t,"QROOT=C/'production_candidate_requalification_r1400'","QROOT=C/'affinity_requalification_r1523'")
t=once(t,"RETAINED_CAPACITY=C/'arrival_capture_absolute_budget_plan_r1480/criteria.json'","RETAINED_CAPACITY=C/'rgb_valid_caller_absolute_budget_plan_r1505/criteria.json'")
start=t.index('def source_transition():');end=t.index('\ndef arrival_checks_evidence():',start)
historical=t[start:end].replace('def source_transition():','def caller_source_transition():').replace('ARRIVAL_SOURCE,SOURCE,CALLER_PLAN','ARRIVAL_SOURCE,CALLER_SOURCE,CALLER_PLAN').replace('read(reference(SOURCE))','read(reference(CALLER_SOURCE))')
t=t[:start]+historical+t[end:]
start=t.index('def arrival_checks_evidence():');end=t.index('\ndef actual_arrival_diagnostic(',start)
section=t[start:end].replace('reference(SOURCE)','reference(CALLER_SOURCE)')
section=section.replace("summary=read(reference(ARRIVAL_CHECKS));criteria=read(summary['criteria'])","summary=read(reference(ARRIVAL_CHECKS));criteria=read(summary['criteria']);active=read(reference(SOURCE))")
section=section.replace("fresh_cases=len(all_ids)","fresh_cases=0,retained_cases=len(all_ids),execution_manifest=reference(CALLER_SOURCE),reexecuted=False")
section=section.replace("need(off['canonical_source_sha256'].get(item['path'])==item['sha256'],'current child project import not frozen')","need(off['canonical_source_sha256'].get(item['path'])==item['sha256']\n                             and active['canonical_source_sha256'].get(item['path'])==item['sha256'],\n                             'historical child actual project import differs from current bytes')")
t=t[:start]+section+t[end:]
t=function(t,'qualification_dependencies_current',(D/'qualification_support.txt').read_text())
t += '\n'+(D/'affinity_support.txt').read_text()
t=once(t,"retained_caller_checks=reference(C/'rgb_valid_caller_checks_r1497/results.json'))", "retained_caller_checks=reference(C/'rgb_valid_caller_checks_r1497/results.json'),\n        **affinity_prerequisites())")
texts[n]=t

# Mechanical current-run names are distinct from retained historical records.
for n in ('prepare_affinity_full_r1525.py','launch_affinity_full_r1527.py'):
 t=texts[n]
 t=t.replace("CONTROL_SOURCE=C/'source_manifest_r1471.json'","CONTROL_SOURCE=C/'source_manifest_r1506.json'")
 t=t.replace("QROOT=C/'production_candidate_requalification_r1400'","QROOT=C/'affinity_requalification_r1523'")
 t=t.replace("qualification['source_manifest']==reference(BASE_SOURCE)","qualification['source_manifest']==reference(SOURCE)")
 t=t.replace("qreview['source_manifest']==reference(BASE_SOURCE)","qreview['source_manifest']==reference(MANIFEST)")
 t=t.replace("runtime_review_r1494/results.json","runtime_review_r1518/results.json")
 t=t.replace("previous_doc['protected_original_refs_unchanged'] is True and len(previous_doc['checks'])==31", "previous_doc['arm_review_correction']['original_review']==reference(C/'runtime_review_r1511/results.json') and len(previous_doc['checks'])==32")
 t=t.replace("previous_doc['audit_correction']['original_review']==reference(C/'runtime_review_r1485/results.json')", "previous_doc['candidate_full_phase_passed'] is True and previous_doc['all32_evidence_checks_passed'] is False")
 t=t.replace("len(previous['checks'])==31 and previous['protected_original_refs_unchanged']", "len(previous['checks'])==32 and previous['candidate_full_phase_passed'] is True")
 t=t.replace("previous['audit_correction']['original_review']==reference(C/'runtime_review_r1485/results.json')", "previous['arm_review_correction']['original_review']==reference(C/'runtime_review_r1511/results.json')")
 t=t.replace('qualification_reexecuted=False','qualification_reexecuted=True').replace('fresh_qualification_case_count=0','fresh_qualification_case_count=7').replace('retained_qualification_case_count=7','retained_qualification_case_count=0').replace('qualification_sources_unchanged=True','qualification_sources_unchanged=False')
 current='SOURCE' if n.startswith('prepare_') else 'MANIFEST'
 t=t.replace('qualification_execution_manifest=reference(BASE_SOURCE)',f'qualification_execution_manifest=reference({current})')
 fields="'perception_candidate_record','perception_candidate_plan','retained_caller_checks'"
 more=fields+",'process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt'"
 t=t.replace(fields,more)
 texts[n]=t

n='prepare_affinity_full_r1525.py';t=texts[n]
line=next(x for x in t.splitlines() if x.startswith('FACTOR='))
t=once(t,line,"FACTOR='physics2_graph4_prediction2_v1 with bounded all-current-thread binding; same A scene/model/algorithms/speed/clocks/fault/gates; added descriptive affinity observations are separately disclosed'")
t=t.replace("reference(C/'checkpoint_r1498/PROGRESS.json')","reference(C/'runtime_review_r1518/results.json')")
t=t.replace('master.update(prerequisites=prerequisites,','master.update(cpu_policy_acceptance_separate_from_original30=True,cpu_policy_requires_actual_task_receipts=True,\n    observation_difference=\'thread affinity/starttime sampling and directional-worker role classification added to existing two-second sampler; no pure causal wall-speedup claim\',\n    prerequisites=prerequisites,')
t=t.replace('runtime.update(prerequisites=prerequisites,','runtime.update(cpu_policy_acceptance_separate_from_original30=True,cpu_policy_requires_actual_task_receipts=True,\n    prerequisites=prerequisites,')
texts[n]=t

n='prepare_affinity_absolute_budget_r1524.py';t=texts[n]
t=t.replace('ANALYSIS,SOURCE,RESUME,C,CALLER_PLAN,ARRIVAL_CHECKS','ANALYSIS,SOURCE,RESUME,C,CALLER_PLAN,ARRIVAL_CHECKS,affinity_prerequisites')
t=t.replace('components=component_evidence();wiring=arrival_checks_evidence();transition=source_transition()','components=component_evidence();wiring=arrival_checks_evidence();transition=source_transition();affinity=affinity_prerequisites()')
t=t.replace("runtime_review_r1494/results.json","runtime_review_r1518/results.json")
t=t.replace('caller_algorithm_correction_separately_declared=True','affinity_policy_separately_declared=True')
t=once(t,"write_new(CAPACITY_PLAN,plan)","plan.update(affinity)\nwrite_new(CAPACITY_PLAN,plan)")
texts[n]=t

n='launch_affinity_full_r1527.py';t=texts[n]
t=once(t,"old_ref=reference(C/'production_full_chain_r1391/criteria.json')","old_ref=reference(C/'rgb_valid_caller_full_r1507/criteria.json')")
t=once(t,"assert old['source_manifest']==reference(BASE_SOURCE) and old['production_candidate_record']==record_ref", "assert old['source_manifest']==reference(CONTROL_SOURCE) and old['production_candidate_record']==record_ref")
t=once(t,"assert old['phase_qualification']==reference(qualification)","assert old['phase_qualification']==reference(C/'production_candidate_requalification_r1400/qualification/accepted_phase_qualification.json')\nassert qreview['process_affinity_record']==source['process_affinity_record']==prerequisites['process_affinity_record']")
t=once(t,"launch_doc=copy.deepcopy(old)","normalized_old=list(old['argv']);normalized_new=list(argv)\nfor flag in ('--output','--source-manifest','--gpu-inference-channel','--render-session','--closure-phase-qualification'):\n    normalized_old[normalized_old.index(flag)+1]='<bound-new-run>'\n    normalized_new[normalized_new.index(flag)+1]='<bound-new-run>'\nassert normalized_old==normalized_new,'single-factor launch changed an undeclared physical argument'\nlaunch_doc=copy.deepcopy(old)")
t=once(t,"for field in ('codec_source_plan'","launch_doc.update(**{k:prerequisites[k] for k in ('process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt')})\nfor field in ('codec_source_plan'")
texts[n]=t

# Review retains all original checks; only ARM physical telemetry evidence is corrected.
n='review_affinity_full_r1531.py';t=texts[n]
t=t.replace('QUALIFICATION_SOURCE = RETAINED_COMMON_SOURCE','QUALIFICATION_SOURCE = MANIFEST')
t=t.replace("CONTROL_SOURCE = C/'source_manifest_r1471.json'","CONTROL_SOURCE = C/'source_manifest_r1506.json'\nAFFINITY_PLAN = C/'affinity_plan_r1520/criteria.json'")
t=once(t,"CONTROL_SOURCE = C/'source_manifest_r1506.json'","CONTROL_SOURCE = C/'source_manifest_r1506.json'\nRESUME_SOURCE = C/'source_manifest_r1471.json'")
t=once(t,"request.get('source_manifest')==reference(CONTROL_SOURCE)","request.get('source_manifest')==reference(RESUME_SOURCE)")
t=t.replace("QUALIFICATION_ROOT = C/'production_candidate_requalification_r1400'","QUALIFICATION_ROOT = C/'affinity_requalification_r1523'")
t=t.replace('source_transition as caller_source_transition,','caller_source_transition, source_transition as affinity_source_transition,')
t=t.replace('historical_arrival_transition(),caller_source_transition()]','historical_arrival_transition(),caller_source_transition(),affinity_source_transition()]')
t=t.replace('FAILED_STORAGE_PLAN,CODEC_PLAN,ARRIVAL_PLAN,CALLER_PLAN]:','FAILED_STORAGE_PLAN,CODEC_PLAN,ARRIVAL_PLAN,CALLER_PLAN,AFFINITY_PLAN]:')
t=t.replace("runtime_review_r1494/results.json","runtime_review_r1518/results.json")
t=t.replace("len(previous.get('checks',{}))!=31","len(previous.get('checks',{}))!=32")
t=t.replace("or previous.get('protected_original_refs_unchanged') is not True\n            or previous['audit_correction']['original_review']!=reference(C/'runtime_review_r1485/results.json')", "or previous.get('candidate_full_phase_passed') is not True\n            or previous['arm_review_correction']['original_review']!=reference(C/'runtime_review_r1511/results.json')")
t=t.replace('protected1494','protected1518').replace('actual1484','actual1510')
t=t.replace("arm_errors=[];arm_reports=[];suppressed_steps=set()","arm_errors=[];arm_reports=[];suppressed_steps=set();arm_owner_evidence=None")
a=t.index('            found=set();previous_ctrl=None',t.index('arm_errors=[];'));b=t.index('\n        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:',a)
t=t[:a]+'''            arm_helper=checked_path(codec_prerequisites()['arm_owner_review_helper'])
            arm_spec=importlib.util.spec_from_file_location('isolated_arm_owner_readonly',arm_helper)
            arm_module=importlib.util.module_from_spec(arm_spec);arm_spec.loader.exec_module(arm_module)
            arm_owner_evidence=arm_module.verify_arm_owner_steps(P,G,json.loads(MANIFEST.read_bytes()),
                actual_config,graph_config,execution_config,arm_config,arm_status,arm_reports,suppressed_steps)
'''.rstrip()+t[b:]
t=t.replace("result['arm_write_barrier']=dict(reports=arm_reports,errors=arm_errors,","result['arm_write_barrier']=dict(reports=arm_reports,errors=arm_errors,owner_step_evidence=arm_owner_evidence,")
t=t.replace("active_record.get('qualification_reexecuted') is False","active_record.get('qualification_reexecuted') is True").replace("active_record.get('fresh_qualification_case_count')==0","active_record.get('fresh_qualification_case_count')==7").replace("active_record.get('retained_qualification_case_count')==7","active_record.get('retained_qualification_case_count')==0")
a=t.index("    _require_review(all(item.get('plan')==reference(LOADER_PLAN)",t.index('def verify_fresh_production_qualification'));b=t.index("    iso=json.loads",a)
t=t[:a]+'''    affinity=codec_prerequisites()
    _require_review(review.get('plan')==qcriterion.get('plan')==affinity['affinity_source_plan']
        and review.get('affinity_checks')==qcriterion.get('affinity_checks')==affinity['affinity_checks']
        and review.get('process_affinity_record')==qcriterion.get('process_affinity_record')==affinity['process_affinity_record']
        and review.get('source_manifest')==qcriterion.get('source_manifest')==reference(QUALIFICATION_SOURCE)
        and review.get('loader_checks')==loader_checks_ref and review.get('loader_checks_reexecuted') is False
        and review.get('production_candidate_record')==record_ref
        and qcriterion.get('maximum_entries')==1 and qcriterion.get('automatic_retry') is False
        and qcriterion.get('user_resume')==reference(C/'resume_r1513/authorization.json')
        and qcriterion.get('cpus')==[8,9] and qcriterion.get('actual_role_policy_exercised') is False,
        'fresh affinity qualification did not bind current source and historical loader evidence')
'''+t[b:]
t=t.replace('fresh_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False','fresh_case_count=7,retained_qualification_case_count=0,qualification_reexecuted=True')
point="        required_missing = any(x['required']"
at=t.index(point)
t=t[:at]+'''        # CPU startup binding and descriptive sampling are separate from original30/diagnostic acceptance.
        try:
            cpu_ref=codec_prerequisites()['affinity_evidence_helper'];cpu_path=checked_path(cpu_ref)
            cpu_spec=importlib.util.spec_from_file_location('isolated_affinity_readonly',cpu_path)
            cpu_module=importlib.util.module_from_spec(cpu_spec);cpu_spec.loader.exec_module(cpu_module)
            cpu_startup=cpu_module.verify_startup_roles(P,reference(MANIFEST))
            result['cpu_policy_binding']=dict(passed=True,helper=cpu_ref,proof=cpu_startup,
                independent_of_original30=True,real_time_acceptance=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['cpu_policy_binding']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                independent_of_original30=True,real_time_acceptance=False)
        if result['cpu_policy_binding']['passed']:
            try:
                result['cpu_affinity_observation']=cpu_module.summarize_samples(C/'performance_r1532/samples.jsonl',cpu_startup)
            except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
                result['cpu_affinity_observation']=dict(complete_continuous_coverage_claimed=False,error=type(exc).__name__+': '+str(exc))
        else:
            result['cpu_affinity_observation']=dict(complete_continuous_coverage_claimed=False,not_evaluated='startup binding incomplete')
'''+t[at:]
texts[n]=t

n='preflight_affinity_full_r1524.py';t=texts[n]
t=t.replace("actual_original=module.C/'runtime_review_r1494/reviewer.py'","actual_original=module.C/'runtime_review_r1511/reviewer.py'")
t=t.replace('assert len(old)==31 and len(new)==32 and all(new[name]==value for name,value in old.items())','assert len(old)==len(new)==32 and old==new')
t=t.replace('retained_30_predicates_exact=True','retained_29_physical_check_predicates_exact=True,arm_evidence_implementation_corrected=True')
texts[n]=t

n='manual_pause_affinity_template_r1525.py';t=texts[n]
t=once(t,"('resume_progress',C/'resume_r1384/authorization.json')","('resume_progress',C/'resume_r1513/authorization.json')")
texts[n]=t

hooks=json.loads((B/'staging_resume_r1516/affinity_trial/SAMPLER_HOOKS.json').read_bytes())
n='load_affinity_full_r1532.py';t=texts[n]
assert hashlib.sha256(Path(hooks['base']['path']).read_bytes()).hexdigest()==hooks['base']['sha256']
for hook in hooks['changes']:t=once(t,hook['old'],hook['new'],hook['required_occurrences'])
t=once(t,"assert [x['case_id'] for x in batch['cases']]", "actual_affinity_helper=reference(capture_process.__code__.co_filename)\nassert actual_affinity_helper==batch['affinity_evidence_helper']\nassert [x['case_id'] for x in batch['cases']]")
t=once(t,"affinity_helper=reference(Path(__file__).with_name('affinity_runtime_evidence_r1532.py'))","affinity_helper=actual_affinity_helper")
texts[n]=t

for name,t in texts.items():
    ast.parse(t)
    (D/name).write_text(t)

# Exact staging diff: active template files are never written here.
patch=''
for old,new in FILES.items():
    patch+=''.join(difflib.unified_diff((B/old).read_text().splitlines(True),texts[new].splitlines(True),fromfile=str(B/old),tofile=str(B/new)))
(D/'helpers.patch').write_text(patch)
print(json.dumps({'staged_helpers':list(texts),'algorithm_or_service_executed':False}))
