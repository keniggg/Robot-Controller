"""Stage the original thirty-two review checks for one unchanged-source B case."""
import ast
from hashlib import sha256
import json
from pathlib import Path

D = Path(__file__).resolve().parent
BASE = D.parent/'observer32_full/review_observer32_full_r1656.py'
ORIGINAL = D.parents[1]/'review_prepare_delivery_full_r1629.py'
OUT = D/'review_observer32_withheld_B_r1661.py'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
BASE_SHA = 'e47e90d05e62ea34ade097408a298d6b15e9bc2ac17bd6eceb867273a7d1a83e'


def ref(path):
    return dict(path=str(path),sha256=sha256(path.read_bytes()).hexdigest())


def calls(tree):
    return [ast.dump(n) for n in ast.walk(tree) if
        isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check']


def assignments(tree,name):
    main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
    return [ast.dump(n) for n in ast.walk(main) if isinstance(n,ast.Assign) and
        [target.id for target in n.targets if isinstance(target,ast.Name)]==[name]]


def main():
    assert ref(BASE)['sha256']==BASE_SHA
    old=BASE.read_text();source=old

    def once(a,b):
        nonlocal source
        assert source.count(a)==1,(a,source.count(a))
        source=source.replace(a,b)

    once("MASTER_PATH = C/'observer32_full_plan_r1646/criteria.json'","""MASTER_PATH = C/'observer32_withheld_B_plan_r1658/criteria.json'
HISTORICAL_OBSERVER_PLAN = C/'observer32_full_plan_r1646'
A_CONTROL_REVIEW = C/'runtime_review_r1656/results.json'
A_CONTROL_REVIEW_SHA = '061c75f541d03820d168068c8d8b30ebb57c42ad2f5e30a5d34783b3cc045922'
B_INITIAL = C/'initial_pose_preflight_r1302/B/results.json'
B_PREFLIGHT = C/'initial_pose_preflight_r1302/B/geometric_acceptance.json'
B_WORLD = C/'rectangular_box_r873/box/world.json'
B_INPUT_SHA = '4ddd1d070ae6cf682940f583fe2f752db19919b2b1bd2f99eb4fd145b722a7ed'
B_PREFLIGHT_SHA = 'c8666988d92dbf7e1601570b3eaad2129bbbe980e1e9c12ab8497183503e7159'
B_WORLD_SHA = 'dd526dbdd5e20a1da3c3ea6db3bae0eac3ffbf81bc48d8dd2e16c03bbee3f1d0'""")
    start=source.index('REVIEWER = ')
    end=source.index('RETAINED_COMMON_SOURCE = ',start)
    source=source[:start]+"""REVIEWER = Path(__file__).resolve()
B_FACTOR = 'withheld_B_initial_pose_only'
"""+source[end:]
    once("CODEC_SUPPORT = REVIEWER.with_name('observer32_live_support.py')",
        "CODEC_SUPPORT = REVIEWER.parent.parent/'observer32_full/observer32_live_support.py'")
    once('sys.path.insert(0,str(REVIEWER.parent))\nfrom observer32_live_support import prerequisite_records as codec_prerequisites',
        """sys.path.insert(0,str(CODEC_SUPPORT.parent))
from observer32_live_support import prerequisite_records as _a_codec_prerequisites


def codec_prerequisites():
    kept = _a_codec_prerequisites()
    budget = reference(MASTER_PATH.parent/'absolute_budget.json')
    current = _read_bound(budget)
    previous = kept['absolute_budget_evidence']
    names = ('absolute_task_growth_budget_bytes','ssd_available_floor_bytes',
        'minimum_available_before_start_bytes','monitor_period_sec')
    if (current['source_manifest'] != reference(MANIFEST)
            or current['authorization'] != reference(ACTIVE_CONTINUATION)
            or any(current[name] != previous[name] for name in names)):
        raise ValueError('B capacity receipt changes the declared A resource policy')
    kept.update(absolute_budget_plan=budget,
        absolute_budget_evidence=dict(previous,plan=budget))
    return kept""")
    once("plan_ref = reference(MASTER_PATH.parent/'source_transition.json')",
        "plan_ref = reference(HISTORICAL_OBSERVER_PLAN/'source_transition.json')")
    for a,b in {
        "[x.get('case_id') for x in master['cases']]!=['A'] or case_id!='A'":
            "[x.get('case_id') for x in master['cases']]!=['B'] or case_id!='B'",
        "expected=dict(launch_root=str(C/'observer32_full_r1647'),":
            "expected=dict(launch_root=str(C/'observer32_withheld_B_r1658'),",
        "link_root=str(C/'link_r1648'),render_root=str(C/'render_task_r1649'),":
            "link_root=str(C/'link_r1659'),render_root=str(C/'render_task_r1660'),",
        "task_name='observer32_full_r1650',task_unit='simulation-observer32-full-r1650.service',":
            "task_name='observer32_withheld_B_r1661',task_unit='simulation-observer32-withheld-b-r1661.service',",
        "render_unit='simulation-render-data-r1649.service',review_output=str(C/'runtime_review_r1651'),":
            """render_unit='simulation-render-data-r1660.service',review_output=str(C/'runtime_review_r1661'),
        load_unit='simulation-observer32-withheld-b-load-r1662.service',load_output=str(C/'performance_r1662'),""",
        "parser.add_argument('--case',required=True,choices=('A',))":
            "parser.add_argument('--case',required=True,choices=('B',))",
        "same_scene_and_physical_parameters=True,observer_queue_changed=True,":
            "same_physical_parameters=True,configured_initial_scene_changed=True,observer_queue_changed=False,",
    }.items():
        once(a,b)
    assert source.count('OBSERVER_FACTOR')==3
    source=source.replace('OBSERVER_FACTOR','B_FACTOR')
    start=source.index("    expected_previous=C/'runtime_review_r1589/results.json'")
    end=source.index("    if not isinstance(CASE.get('scene_case')",start)
    source=source[:start]+"""    PREVIOUS_REVIEW_REF = reference(A_CONTROL_REVIEW)
    prior = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    if (CASE.get('previous_review') != PREVIOUS_REVIEW_REF['path']
            or master.get('baseline_review') != PREVIOUS_REVIEW_REF
            or _read_bound(runtime_ref).get('previous_run') != PREVIOUS_REVIEW_REF
            or CASE.get('initial_scene') != prior['initial_scene']
            or CASE.get('geometry_preflight') != prior['geometry_preflight']
            or CASE.get('world_object') != prior['world_object']):
        raise ValueError('B owner case lacks exact frozen geometry and completed same-source A control')
"""+source[end:]
    once("    # This fragment", "    # This fragment") if '    # This fragment' in source else None
    once("\n\ndef verify_case_input_binding", '''

def verify_withheld_B_history(control_ref):
    """Prove the frozen B input and distinguish earlier B results from this task."""
    control = _read_bound(control_ref)
    if (control_ref['path'] != str(A_CONTROL_REVIEW) or control_ref['sha256'] != A_CONTROL_REVIEW_SHA
            or control.get('case_id') != 'A' or control.get('source_manifest') != reference(MANIFEST)
            or control.get('simulation_phase_success') is not True
            or control.get('all32_evidence_checks_passed') is not True
            or control.get('cleanup_complete') is not True or control.get('review_error') is not None
            or len(control.get('checks',{})) != 32 or not all(control['checks'].values())
            or control.get('lift_tested') is not False or control.get('real_time_performance_accepted') is not False):
        raise ValueError('same-source A control did not seal all thirty-two independent checks')
    initial_ref = reference(B_INITIAL)
    preflight_ref = reference(B_PREFLIGHT)
    world_ref = reference(B_WORLD)
    initial = _read_bound(initial_ref)
    if (initial_ref['sha256'] != B_INPUT_SHA or preflight_ref['sha256'] != B_PREFLIGHT_SHA
            or world_ref['sha256'] != B_WORLD_SHA or initial['case_id'] != 'B'
            or initial.get('world_translation_m') != [0.,.010,0.]
            or initial.get('world_z_rotation_deg') != 0.
            or initial.get('real_mj_step_calls') != 0 or initial.get('blocked_step_attempts') != 0
            or initial.get('object_truth_to_algorithm') is not False
            or initial.get('model_parameters_unchanged') is not True
            or initial.get('world_object_configuration') != world_ref
            or initial.get('initial_collision_rejections') != []
            or initial.get('original_initial_scene') != reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')):
        raise ValueError('frozen initial B offset/world scope differs')
    checked_path(initial['initial_state'])
    old_B=[]
    for name,sha in [('runtime_review_r1357','3ca2b441672fa925c6ed1399b473ece80acadca718b70959fb965d7bfb3189be'),
                     ('runtime_review_r1415','061288a3c0fe20f55ac64ca8d41bc9e9240b704d7427a922f43d741b648ffc8f')]:
        old_ref=reference(C/name/'results.json')
        old=_read_bound(old_ref)
        if (old_ref['sha256'] != sha or old.get('case_id') != 'B' or old.get('simulation_phase_success') is not True
                or old.get('cleanup_complete') is not True or len(old.get('checks',{})) != 29
                or not all(old['checks'].values())):
            raise ValueError('historical B closure result/source attribution differs')
        old_B.append(dict(review=old_ref,source_manifest=old['source_manifest'],check_count=29))
    return dict(paired_same_source_A=control_ref, older_B_reviews=old_B, initial_scene=initial_ref,
        world_object=world_ref,geometry_preflight=preflight_ref,world_y_translation_mm=10,
        initial_pose_for_visibility=initial['initial_arm_joint_positions_rad'],
        source_and_policy_unchanged_from_A=True,
        older_B_results_counted_as_current_trial=False,known_historical_B_input_reused=True)


def verify_case_input_binding''')
    once("""    command=read('command.json',required=True)
    for argv in (launch.get('argv'),command.get('command') if isinstance(command,dict) else None):
        option_once(argv,'--initial-scene'""",
        """    prior = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    paired_launch = _read_bound(reference(C/'observer32_full_r1647/criteria.json'))
    def normalized(argv):
        vector = list(argv)
        for flag in ('--output','--gpu-inference-channel','--render-session','--initial-scene'):
            option_once(vector,flag)
            vector[vector.index(flag)+1] = '<new-case>'
        return vector
    if (paired_launch['source_manifest'] != reference(MANIFEST)
            or normalized(launch['argv']) != normalized(paired_launch['argv'])
            or launch.get('selected_single_factor') != B_FACTOR
            or launch.get('declared_initial_scene') != prior['initial_scene']
            or launch.get('declared_world_object') != prior['world_object']):
        raise ValueError('same-source B run changed physical arguments besides the declared initial scene')
    command=read('command.json',required=True)
    for argv in (launch.get('argv'),command.get('command') if isinstance(command,dict) else None):
        option_once(argv,'--initial-scene'""")
    once("""geometry_preflight=geometry_proof,only_new_factor=CASE['only_new_factor'],previous_review=PREVIOUS_REVIEW_REF,""",
        """geometry_preflight=geometry_proof,only_new_factor=CASE['only_new_factor'],previous_review=PREVIOUS_REVIEW_REF,
        actual_B_input_and_unchanged_A_argument_binding=prior,""")
    start=source.index('    out = args.output.absolute() if args.output else REAUDIT_OUTPUT')
    end=source.index('    if out.parent != C or out.resolve() != out:',start)
    source=source[:start]+"""    out = args.output.absolute() if args.output else REVIEW_OUTPUT
    if out != REVIEW_OUTPUT:
        raise ValueError('review output must be this exact predeclared case output')
"""+source[end:]
    start=source.index("    result['reviewer_owner_path_publication']")
    end=source.index('    documents = {}; raw_files = {}',start)
    source=source[:start]+"""    result['withheld_B_control_history'] = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    result['reviewer_owner_path_publication']=dict(
        kind='withheld_B_untouched_observer32_source',original_frozen_reviewer=reference(
            REVIEWER.parent.parent/'observer32_full/review_observer32_full_r1656.py'),
        actual_publication_reviewer=reference(REVIEWER),immutable_master=MASTER_REF,
        case_reviewer_string=CASE['review_helper'],master_modified=False,
        original_frozen_reviewer_modified=False,original32_check_call_asts_unchanged=True)
"""+source[end:]
    start=source.index("        result['cleanup'] = prior_cleanup")
    end=source.index("        result.update(display_before=display_before",start)
    source=source[:start]+"""        owned = [(RENDER_UNIT, 'simulation_validation.render_broker', RENDER/'session.json'),
                 (DISPATCH, 'simulation_validation.gpu_registration_dispatch', LINK/'session.json'),
                 (BROKER, 'simulation_validation.gpu_broker', LINK/'session.json')]
        cleanup = ([close_render_reviewed()]+[close_exact(unit, module, session) for unit, module, session in owned[1:]]
            if inactive(task_at_cleanup) else [dict(unit=unit, attempted=False,
                error='task is no longer inactive; owned data service left untouched', after=unit_info(unit))
                for unit, _, _ in owned])
        result['cleanup'] = cleanup
        result['cleanup_complete'] = all(not row.get('error') and inactive(row['after']) for row in cleanup)
"""+source[end:]
    expected=ast.parse(ORIGINAL.read_text());before=ast.parse(old);after=ast.parse(source)
    assert calls(expected)==calls(before)==calls(after) and len(calls(after))==32
    assert all(assignments(expected,name)==assignments(after,name) for name in ('expected_check_names','passed'))
    assert 'REAUDIT_' not in source and 'prior_cleanup' not in source
    with OUT.open('x') as handle:
        handle.write(source)
    doc=dict(schema=1,kind='one_frozen_B_case_review_preparation',staged_reviewer=ref(OUT),
        area='isolated actual supplemental view through loaded closure, no lift',
        original_A_reviewer=ref(BASE),original_A_evidence=ref(C/'runtime_review_r1656/results.json'),
        historical_B=[ref(C/name/'results.json') for name in ('runtime_review_r1357','runtime_review_r1415')],
        source_manifest=ref(C/'source_manifest_r1646.json'),initial_scene=ref(C/'initial_pose_preflight_r1302/B/results.json'),
        geometry_preflight=ref(C/'initial_pose_preflight_r1302/B/geometric_acceptance.json'),
        original_check_count=32,original_check_asts_preserved=True,original_pass_aggregation_ast_preserved=True,
        expected_review_output=str(C/'runtime_review_r1661'),staged_only=True,execution_started=False,
        invocation=['/usr/bin/python3','-B',str(OUT),'--case','B'],
        prior_review_edited=False,canonical_sources_changed=False,ssd_written=False)
    p=D/'REVIEW_PREPARATION_R1661.json'
    with p.open('x') as handle:
        json.dump(doc,handle,indent=2);handle.write('\n')
    print(json.dumps(dict(reviewer=ref(OUT),preparation=ref(p))))


if __name__=='__main__':
    main()
