"""Generate only the withheld-B reviewer and its preparation artifacts."""
import ast
import difflib
import hashlib
from pathlib import Path

B=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017')
D=B/'staging_prod_withheld_r1410/review_proposal'
old=(B/'review_production_chain_r1406.py').read_text()
assert hashlib.sha256(old.encode()).hexdigest()=='4231b8e1ea923ec380eb9e91c42d8516ea0e4ba7741d08ad5c7c12428bc23980'
text=old


def once(before,after):
    global text
    if text.count(before)!=1:
        raise ValueError('one exact source fragment required: '+before[:120])
    text=text.replace(before,after,1)


def replace_function(name,replacement):
    global text
    tree=ast.parse(text)
    matches=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name==name]
    assert len(matches)==1
    node=matches[0];lines=text.splitlines(True)
    text=''.join(lines[:node.lineno-1])+replacement.strip()+'\n\n'+''.join(lines[node.end_lineno:])


once("MASTER_PATH = C/'production_full_chain_plan_r1406/criteria.json'",
     "MASTER_PATH = C/'production_withheld_plan_r1410/criteria.json'")
replace_function('configure_case','''
def configure_case(case_id):
    global MASTER_REF, CASE, LAUNCH_ROOT, LINK, RENDER, P, G, TASK, RENDER_UNIT, RUNTIME_PLAN, REVIEW_OUTPUT, PREVIOUS_REVIEW_REF
    MASTER_REF=reference(MASTER_PATH)
    master=json.loads(checked_path(MASTER_REF).read_bytes())
    timed_pause=verify_timed_pause_request()
    history=verify_withheld_history()
    deadline_owner=verify_withheld_deadline_binding()
    if (master.get('deadline_owner_binding')!=deadline_owner
            or master.get('timed_pause_request')!=timed_pause['reference']
            or master.get('new_user_deadline')!=USER_PAUSE_DEADLINE
            or master.get('schema')!=1 or master.get('source_manifest')!=reference(MANIFEST)
            or master.get('user_resume')!=reference(C/'resume_r1384/authorization.json')
            or master.get('maximum_complete_task_entries')!=1 or master.get('automatic_retry') is not False
            or master.get('stop_on_infrastructure_failure') is not True
            or master.get('manual_case_launch_only') is not True
            or not isinstance(master.get('cases'),list)
            or [x.get('case_id') for x in master['cases']]!=['B'] or case_id!='B'):
        raise ValueError('bounded withheld-B source/resume/deadline/single-entry contract differs')
    for key in ('baseline_review','paired_control_review','retained_original_a_review'):
        if master.get(key)!=history[key]:
            raise ValueError('withheld comparison/reference role differs: '+key)
    verify_retained_qualification_declaration(master,require_count=False)
    CASE=master['cases'][0]
    expected=dict(launch_root=str(C/'production_withheld_r1411'),link_root=str(C/'link_r1412'),
        render_root=str(C/'render_task_r1413'),task_name='production_withheld_r1414',
        task_unit='simulation-production-withheld-r1414.service',render_unit='simulation-render-data-r1413.service',
        review_output=str(C/'runtime_review_r1415'),runtime_plan=str(C/'production_withheld_plan_r1410/runtime_criteria.json'),
        review_helper=str(W/'.runtime/simulation_resume_r1017/review_production_withheld_r1415.py'))
    if any(CASE.get(k)!=v for k,v in expected.items()):
        raise ValueError('withheld-B owner/path identities differ')
    for key in ('launch_root','link_root','render_root','review_output'):
        path=Path(CASE[key])
        if path.parent!=C or path.resolve()!=path:
            raise ValueError('canonical direct campaign child required: '+key)
    old_case=history['original_b_case']
    for key in ('initial_scene','world_object','geometry_preflight','scene_case'):
        if CASE.get(key)!=old_case[key]:
            raise ValueError('withheld B must retain its original predeclared input: '+key)
    if not isinstance(CASE.get('only_new_factor'),str) or not CASE['only_new_factor']:
        raise ValueError('withheld scene-only factor description required')
    expected_previous=C/'runtime_review_r1395/results.json'
    if type(CASE.get('previous_review')) is not str or CASE['previous_review']!=str(expected_previous):
        raise ValueError('withheld predecessor must be the actual new ordinary-candidate A1395')
    PREVIOUS_REVIEW_REF=history['paired_control_review']
    LAUNCH_ROOT=Path(CASE['launch_root']);LINK=Path(CASE['link_root']);RENDER=Path(CASE['render_root'])
    TASK=CASE['task_unit'];RENDER_UNIT=CASE['render_unit'];RUNTIME_PLAN=Path(CASE['runtime_plan'])
    REVIEW_OUTPUT=Path(CASE['review_output']);P=LINK/'experiments'/CASE['task_name']/'physics';G=P/'production_graph'
    return master
''')

# Each new task must openly distinguish a reused qualification from a fresh run.
once("    for record in (launch,runtime):\n        if (record.get('case_id')", "    for record in (launch,runtime):\n        verify_retained_qualification_declaration(record)\n        if record.get('deadline_owner_binding')!=verify_withheld_deadline_binding():\n            raise ValueError('withheld launch/runtime deadline owner binding differs')\n        if (record.get('case_id')")
once("def verify_fresh_production_qualification(read,actual_config,graph_config,parameter_path):",
     "def verify_retained_production_qualification(read,actual_config,graph_config,parameter_path):")
once("            result['speed_requalification']=verify_fresh_production_qualification(",
     "            result['speed_requalification']=verify_retained_production_qualification(")
once("        fresh_case_count=7,retained_qualification_case_count=0,qualification_reexecuted=True,",
     "        fresh_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False,\n        qualification_sources_unchanged=True,qualification_source_run_fresh_case_count=7,")
once("        'actual evaluator, graph and worker did not all use the newly sealed candidate qualification')",
     "        'actual evaluator, graph and worker did not all use the same retained candidate qualification')")
once("            'fresh candidate qualification/runtime binding incomplete: '+'; '.join(qualification_errors))",
     "            'retained candidate qualification/runtime binding incomplete: '+'; '.join(qualification_errors))")
once("    parser.add_argument('--case',required=True,choices=('A',))",
     "    parser.add_argument('--case',required=True,choices=('B',))")
once("        runtime_plan=reference(RUNTIME_PLAN),user_resume=reference(C/'resume_r1384/authorization.json'),",
     "        runtime_plan=reference(RUNTIME_PLAN),user_resume=reference(C/'resume_r1384/authorization.json'),\n        withheld_history=verify_withheld_history(),qualification_reexecuted=False,\n        deadline_owner_binding=verify_withheld_deadline_binding(),")

support=(D/'withheld_review_support.py').read_text()
insert=text.index('\ndef main():')
text=text[:insert]+'\n\n'+support[support.index('def verify_withheld_history'): ]+'\n'+text[insert:]
old_tree=ast.parse(old);tree=ast.parse(text);compile(tree,'review_production_withheld_r1415.py','exec')


def predicates(tree):
    return {n.args[0].value:ast.dump(n.args[1],include_attributes=False) for n in ast.walk(tree)
        if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check'
        and len(n.args)>1 and isinstance(n.args[0],ast.Constant) and isinstance(n.args[0].value,str)}


assert len(predicates(tree))==29 and predicates(tree)==predicates(old_tree)
path=D/'review_production_withheld_r1415.py'
path.write_text(text)
(D/'review_production_withheld_r1415.patch').write_text(''.join(difflib.unified_diff(
    old.splitlines(True),text.splitlines(True),fromfile='review_production_chain_r1406.py',
    tofile='review_production_withheld_r1415.py')))
print(path)
print(hashlib.sha256(path.read_bytes()).hexdigest())
print('29 check names and predicate ASTs identical; reviewer not executed')
