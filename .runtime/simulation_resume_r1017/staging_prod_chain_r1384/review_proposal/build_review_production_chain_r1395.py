"""Prepare review1395 text/diff only. Never execute the reviewer or touch SSD."""
import ast
import difflib
import hashlib
from pathlib import Path

B=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017')
ROOT=B/'staging_prod_chain_r1384/review_proposal'
old=(B/'review_completion_r1349.py').read_text()
text=old

def once(before,after):
    global text
    if text.count(before)!=1:
        raise ValueError('review preparation expected one exact fragment: '+before[:100])
    text=text.replace(before,after,1)

def replace_function(name,new):
    global text
    tree=ast.parse(text)
    nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name==name]
    if len(nodes)!=1:
        raise ValueError('review function is not unique: '+name)
    n=nodes[0];lines=text.splitlines(True)
    text=''.join(lines[:n.lineno-1])+new.strip()+'\n\n'+''.join(lines[n.end_lineno:])

once("MASTER_PATH = C/'complete_batch_plan_r1344/criteria.json'",
     "MASTER_PATH = C/'production_full_chain_plan_r1406/criteria.json'")
once("MANIFEST = C/'source_manifest_r1341.json'", "MANIFEST = C/'source_manifest_r1403.json'\nCOMPLETION_SOURCE = C/'source_manifest_r1341.json'\nLOADER_SOURCE = C/'source_manifest_r1387.json'\nLOADER_TEST_SOURCE = C/'source_manifest_r1398.json'\nLOADER_PROBE_SOURCE = C/'source_manifest_r1401.json'\nLOADER_PLAN = C/'production_loader_plan_r1386/criteria.json'\nLOADER_CORRECTION_PLAN = C/'production_loader_test_correction_r1398/criteria.json'\nLOADER_PROBE_CORRECTION_PLAN = C/'production_loader_probe_correction_r1401/criteria.json'\nWORKER_FIXTURE_CORRECTION_PLAN = C/'worker_prefix_test_correction_r1403/criteria.json'\nSOURCE_CORRECTIONS = [\n    (LOADER_CORRECTION_PLAN, LOADER_SOURCE, LOADER_TEST_SOURCE, W/'simulation_validation/test_production_candidate_loader.py'),\n    (LOADER_PROBE_CORRECTION_PLAN, LOADER_TEST_SOURCE, LOADER_PROBE_SOURCE, W/'.runtime/simulation_resume_r1017/production_loader_real_probe_r1388.py'),\n    (WORKER_FIXTURE_CORRECTION_PLAN, LOADER_PROBE_SOURCE, MANIFEST, W/'simulation_validation/test_graph_ipc_wall_budget.py'),\n]\nLOADER_CHECKS = C/'production_loader_checks_r1404/results.json'\nQUALIFICATION_ROOT = C/'production_candidate_requalification_r1400'\nTIMED_PAUSE_REQUEST = C/'deadline_r1405/request.json'\nTIMED_PAUSE_SHA256 = 'f5f487daac951636ad450bdf27021103bcdbac1cdd97258c5197aaea99c917d8'\nUSER_PAUSE_DEADLINE = '2026-11-13T20:42:49Z'\nLOADER_CHECK_RUNNER = W/'.runtime/simulation_resume_r1017/run_production_loader_tests_r1388.py'\nLOADER_REAL_PROBE = W/'.runtime/simulation_resume_r1017/production_loader_real_probe_r1388.py'")
text=text.replace("C/'resume_r1370/authorization.json'","C/'resume_r1384/authorization.json'")
once("or record.get('timed_pause_request','missing') is not None\n                or record.get('user_pause_deadline','missing') is not None",     "or record.get('timed_pause_request')!=verify_timed_pause_request()['reference']\n                or record.get('user_pause_deadline')!=USER_PAUSE_DEADLINE")

replace_function('configure_case', '''
def configure_case(case_id):
    global MASTER_REF, CASE, LAUNCH_ROOT, LINK, RENDER, P, G, TASK, RENDER_UNIT, RUNTIME_PLAN, REVIEW_OUTPUT, PREVIOUS_REVIEW_REF
    MASTER_REF=reference(MASTER_PATH)
    master=json.loads(checked_path(MASTER_REF).read_bytes())
    timed_pause=verify_timed_pause_request()
    if (master.get('timed_pause_request')!=timed_pause['reference']
            or master.get('new_user_deadline')!=USER_PAUSE_DEADLINE):
        raise ValueError('master must bind the new actual five-hour pause request')
    if (master.get('schema')!=1 or master.get('source_manifest')!=reference(MANIFEST)
            or master.get('user_resume')!=reference(C/'resume_r1384/authorization.json')
            or master.get('maximum_complete_task_entries')!=1 or master.get('automatic_retry') is not False
            or master.get('stop_on_infrastructure_failure') is not True
            or master.get('manual_case_launch_only') is not True
            or not isinstance(master.get('cases'),list)
            or [x.get('case_id') for x in master['cases']]!=['A'] or case_id!='A'):
        raise ValueError('new bounded single-case production candidate plan/source contract differs')
    CASE=master['cases'][0]
    expected=dict(launch_root=str(C/'production_full_chain_r1391'),
        link_root=str(C/'link_r1392'),render_root=str(C/'render_task_r1393'),
        task_name='production_full_chain_r1394',task_unit='simulation-production-full-chain-r1394.service',
        render_unit='simulation-render-data-r1393.service',review_output=str(C/'runtime_review_r1395'),
        runtime_plan=str(C/'production_full_chain_plan_r1406/runtime_criteria.json'),
        review_helper=str(W/'.runtime/simulation_resume_r1017/review_production_chain_r1406.py'))
    if any(CASE.get(k)!=v for k,v in expected.items()):
        raise ValueError('new single-case owner/path identities differ')
    for key in ('launch_root','link_root','render_root','review_output'):
        path=Path(CASE[key])
        if path.parent!=C or path.resolve()!=path:
            raise ValueError('canonical direct campaign child required: '+key)
    for key in ('initial_scene','world_object'):
        checked_path(CASE[key])
    expected_previous=C/'runtime_review_r1365/results.json'
    if type(CASE.get('previous_review')) is not str or CASE['previous_review']!=str(expected_previous):
        raise ValueError('predecessor must be the exact sealed1365 path string')
    PREVIOUS_REVIEW_REF=reference(expected_previous)
    previous=json.loads(checked_path(PREVIOUS_REVIEW_REF).read_bytes())
    if previous.get('cleanup_complete') is not True or previous.get('review_error') is not None:
        raise ValueError('previous actual case review/cleanup incomplete')
    baseline_ref=reference(C/'runtime_review_r1349/results.json')
    baseline=json.loads(checked_path(baseline_ref).read_bytes())
    if (master.get('baseline_review')!=baseline_ref
            or baseline.get('source_manifest')!=reference(COMPLETION_SOURCE)
            or baseline.get('simulation_phase_success') is not True or baseline.get('cleanup_complete') is not True
            or len(baseline.get('checks',{}))!=29 or not all(v is True for v in baseline['checks'].values())):
        raise ValueError('retained A baseline must remain actual29/29 under its original1341 source')
    if not isinstance(CASE.get('scene_case'),str) or not CASE['scene_case'] or not CASE.get('only_new_factor'):
        raise ValueError('predeclared scene/factor description required')
    LAUNCH_ROOT=Path(CASE['launch_root']);LINK=Path(CASE['link_root']);RENDER=Path(CASE['render_root'])
    TASK=CASE['task_unit'];RENDER_UNIT=CASE['render_unit'];RUNTIME_PLAN=Path(CASE['runtime_plan'])
    REVIEW_OUTPUT=Path(CASE['review_output']);P=LINK/'experiments'/CASE['task_name']/'physics';G=P/'production_graph'
    return master
''')

# Preserve the actual four old lineage transitions, with newly changed source
# bytes read from their exact1341 archive, then add the explicit fifth transition.
once("    fourth=source_delta(ENDPOINT_SOURCE,MANIFEST,changed=new_changed,added=new_added)",
'''    fourth_archive={str(W/'simulation_validation/production_sensor_graph.py'):
        C/'production_loader_plan_r1386/before/production_sensor_graph.py'}
    fourth=source_delta(ENDPOINT_SOURCE,COMPLETION_SOURCE,changed=new_changed,added=new_added,archived=fourth_archive)''')
once("    current=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']",
     "    current=json.loads(COMPLETION_SOURCE.read_bytes())['canonical_source_sha256']")
once("    return dict(transitions=[first,second,third,fourth],retained_gripper_source=reference(GRIPPER_SOURCE),",
'''    fifth=production_source_transition(campaign=C,workspace=W,current_manifest=LOADER_SOURCE,
        reference=reference,checked_path=checked_path,source_delta=source_delta)
    corrections=[production_fixture_correction_transition(stage,reference=reference,
        checked_path=checked_path,source_delta=source_delta) for stage in SOURCE_CORRECTIONS]
    return dict(transitions=[first,second,third,fourth,fifth['transition'],
            *[proof['transition'] for proof in corrections]],
        production_loader_transition=fifth,production_fixture_corrections=corrections,
        retained_gripper_source=reference(GRIPPER_SOURCE),''')
once("    if actual['sha256']==expected:return dict(original_path=path,source_manifest=manifest,verified=actual,archived=False)",
'''    if actual['sha256']==expected:return dict(original_path=path,source_manifest=manifest,verified=actual,archived=False)
    newly_archived=retained_newly_changed_source(source=source,manifest_ref=manifest,frozen=frozen,
        campaign=C,reference=reference,checked_path=checked_path)
    if newly_archived is not None:return newly_archived''')
once("                    if path not in verified:verified[path]=reference(path)\n                    if frozen.get(path)!=source['sha256'] or verified[path]['sha256']!=source['sha256']:\n                        raise ValueError('current completion test source changed: '+path)",
'''                    if frozen.get(path)!=source['sha256']:
                        raise ValueError('historical completion import differs from its own manifest: '+path)
                    if path not in verified:
                        verified[path]=retained_project_source(source,manifest,frozen)''')
once("    check_proof=verify_completion_checks(checks,reference(MANIFEST),plan_ref)",
     "    check_proof=verify_completion_checks(checks,reference(COMPLETION_SOURCE),plan_ref)")
once("    parser.add_argument('--case',required=True,choices=('A','B','C'))", "    parser.add_argument('--case',required=True,choices=('A',))")
once("runtime_plan=reference(RUNTIME_PLAN),user_resume=reference(C/'resume_r1384/authorization.json'),",
     "runtime_plan=reference(RUNTIME_PLAN),user_resume=reference(C/'resume_r1384/authorization.json'),\n        timed_pause_request=verify_timed_pause_request()['reference'],user_pause_deadline=USER_PAUSE_DEADLINE,")

# The loader is actual ordinary production code with transparent observation.
# Its proof replaces the old AST installation check; all other actual checks stay.
start=text.index('        # New post-COMMIT handoff remains separate')
baseline_start=text.index('        baseline_errors = []; baseline_rows = []; baseline_groups = []; baseline_refs = {}',start)
baseline_end=text.index('\n        worker_sealed = ',baseline_start)
text=text[:baseline_start]+'''        baseline_errors=[];baseline_evidence={}
        graph_configuration=read('production_graph/configuration_criteria.json',required=True)
        try:
            baseline_evidence=verify_actual_production_candidate(read,actual_config,graph,graph_configuration,
                json.loads((LAUNCH_ROOT/'criteria.json').read_bytes()))
        except (KeyError,TypeError,ValueError,AttributeError,OSError) as exc:
            baseline_errors.append(type(exc).__name__+': '+str(exc))
        result['production_candidate_mapped_baseline']=dict(errors=baseline_errors,evidence=baseline_evidence,
            metadata_replaces_original_closed_plan_or_contacts=False)
        check('actual_production_candidate_mapped_baseline_exercised',not baseline_errors,
            'actual ordinary production mapped-baseline execution proof incomplete: '+'; '.join(baseline_errors))
''' + text[baseline_end:]
qstart=text.index('        qualification_errors = []\n')
qend=text.index('\n        tolerance_errors = ',qstart)
text=text[:qstart]+'''        qualification_errors=[]
        try:
            result['speed_requalification']=verify_fresh_production_qualification(
                read,actual_config,graph_config,parameter_path)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            qualification_errors.append(type(exc).__name__+': '+str(exc))
        result['speed_requalification_errors']=qualification_errors
        check('retained_speed_qualification_actual_binding',not qualification_errors,
            'fresh candidate qualification/runtime binding incomplete: '+'; '.join(qualification_errors))
''' + text[qend:]
text=text.replace("'contact_geometry_baseline_candidate_exercised'", "'actual_production_candidate_mapped_baseline_exercised'")
text=text.replace('the required28retained+1completion check set changed','the required28retained+1actual-production check set changed')

# Embed reviewed support rather than depending on mutable staging imports.
source_support=(ROOT/'source_lineage_support.py').read_text().replace("campaign/'loader_plan_r1386/", "campaign/'production_loader_plan_r1386/")
source_support=source_support[source_support.index('def production_source_transition'):]
loader_support=(ROOT/'loader_checks_review_support.py').read_text()
loader_support=loader_support[loader_support.index('def verify_loader_checks'): ]
candidate_support=(ROOT/'candidate_review_support.py').read_text()
candidate_support=candidate_support[candidate_support.index('def _require_review'):]
insert=text.index('\ndef main():')
text=text[:insert]+'\n\n'+source_support+'\n\n'+loader_support+'\n\n'+candidate_support+'\n'+text[insert:]

# Keep acceptance check set exact: one replacement, no silent additions/removals.
tree=ast.parse(text)
old_tree=ast.parse(old)
def check_names(tree):
    return sorted(n.args[0].value for n in ast.walk(tree) if isinstance(n,ast.Call)
        and isinstance(n.func,ast.Name) and n.func.id=='check' and n.args
        and isinstance(n.args[0],ast.Constant) and isinstance(n.args[0].value,str))
before=check_names(old_tree);after=check_names(tree)
expected=sorted('actual_production_candidate_mapped_baseline_exercised' if n=='contact_geometry_baseline_candidate_exercised' else n for n in before)
if len(before)!=29 or after!=expected:
    raise ValueError('new review must preserve28 old check names and replace exactly one')
path=ROOT/'review_production_chain_r1406.py'
path.write_text(text)
(ROOT/'review_production_chain_r1406.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),text.splitlines(True),
    fromfile='review_completion_r1349.py',tofile='review_production_chain_r1406.py')))
print(path)
print(hashlib.sha256(path.read_bytes()).hexdigest())
print('AST parsed; exactly28 check names retained plus1 explicit replacement; reviewer NOT executed')
