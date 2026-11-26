"""Freeze r1651 review routing and compare all original acceptance call ASTs."""
import ast
from hashlib import sha256
import json
from pathlib import Path
import textwrap


D = Path(__file__).resolve().parent
B = D.parent.parent
W = B.parent.parent
BASE = D.parent/'loader_history_provenance/review_prepare_delivery_full_r1629_loader_history_candidate.py'
ORIGINAL = B/'review_prepare_delivery_full_r1629.py'
FRAGMENT = D/'observer32_review_fragment.py'
SUPPORT = B/'support_diagnostic_trial_support_r1595.py'
OUT = D/'review_observer32_full_r1651.py'


def reference(path):
    return dict(path=str(path),sha256=sha256(path.read_bytes()).hexdigest())


def check_calls(value):
    return [ast.dump(node, include_attributes=False) for node in ast.walk(ast.parse(value))
        if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='check']


def main():
    assert reference(BASE)['sha256']=='d2a94cea252457f218fa97bc75719625bf208874ef10160a3d976ca1da43a467'
    assert reference(ORIGINAL)['sha256']=='0184e2411e55393fefe6d6580ac8d14d504bfffce6100d2e81ccf78d6a2d265e'
    source=BASE.read_text()
    def once(old,new):
        nonlocal source
        assert source.count(old)==1,(old, source.count(old))
        source=source.replace(old,new)
    paths={
        "MASTER_PATH = C/'prepare_delivery_full_plan_r1624/criteria.json'":"MASTER_PATH = C/'observer32_full_plan_r1646/criteria.json'",
        "MANIFEST = C/'source_manifest_r1621.json'":"""MANIFEST = C/'source_manifest_r1646.json'
OBSERVER_BASELINE_MANIFEST = C/'source_manifest_r1621.json'
ACTIVE_CONTINUATION = C/'continue_r1642/authorization.json'
OBSERVER_WRITER = W/'simulation_validation/arrival_input_capture.py'
REVIEWER = Path(__file__).resolve()
OBSERVER_FACTOR = 'arrival_observer_queue_slots_32_only'""",
        "CODEC_SUPPORT = W/'.runtime/simulation_resume_r1017/prepare_delivery_trial_support_r1624.py'":"CODEC_SUPPORT = REVIEWER.with_name('observer32_live_support.py')",
        "from prepare_delivery_trial_support_r1624 import prerequisite_records as codec_prerequisites, prepare_delivery_source_transition":
            """from prepare_delivery_trial_support_r1624 import prepare_delivery_source_transition
import support_diagnostic_trial_support_r1595 as _historical_support
sys.path.insert(0,str(REVIEWER.parent))
from observer32_live_support import prerequisite_records as codec_prerequisites""",
        "expected=dict(launch_root=str(C/'prepare_delivery_full_r1625'),":"expected=dict(launch_root=str(C/'observer32_full_r1647'),",
        "        link_root=str(C/'link_r1626'),render_root=str(C/'render_task_r1627'),":"        link_root=str(C/'link_r1648'),render_root=str(C/'render_task_r1649'),",
        "        task_name='prepare_delivery_full_r1628',task_unit='simulation-prepare-delivery-full-r1628.service',":"        task_name='observer32_full_r1650',task_unit='simulation-observer32-full-r1650.service',",
        "        render_unit='simulation-render-data-r1627.service',review_output=str(C/'runtime_review_r1629'),":"        render_unit='simulation-render-data-r1649.service',review_output=str(C/'runtime_review_r1651'),",
        "        runtime_plan=str(C/'prepare_delivery_full_plan_r1624/runtime_criteria.json'),":"        runtime_plan=str(MASTER_PATH.parent/'runtime_criteria.json'),",
        "        review_helper='.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py')":"        review_helper=str(REVIEWER))",
        "or proof['source']!=reference(MANIFEST)":"or proof['source']!=reference(OBSERVER_BASELINE_MANIFEST)",
        "or record.get('selected_single_factor')!='prepare_delivery_candidate_only'":"or record.get('selected_single_factor')!=OBSERVER_FACTOR",
        "or record.get('continuation')!=reference(C/'continue_r1618/authorization.json')":"or record.get('continuation')!=reference(ACTIVE_CONTINUATION)",
        "master['selected_single_factor']==launch['selected_single_factor']=='prepare_delivery_candidate_only'":"master['selected_single_factor']==launch['selected_single_factor']==OBSERVER_FACTOR",
        "master['continuation']==launch['continuation']==reference(C/'continue_r1618/authorization.json')":"master['continuation']==launch['continuation']==reference(ACTIVE_CONTINUATION)",
        "reference(C/'performance_r1630/results.json')":"reference(CASE['load_output']+'/results.json')",
        "reference(C/'prepare_delivery_budget_r1624/criteria.json')":"reference(MASTER_PATH.parent/'absolute_budget.json')",
        "C/'performance_r1630/samples.jsonl'":"Path(CASE['load_output'])/'samples.jsonl'",
        "same_scene_and_physical_parameters=True,observer_queue_changed=False,":"same_scene_and_physical_parameters=True,observer_queue_changed=True,",
        "arm_owner_evidence=arm_module.verify_arm_owner_steps(P,G,json.loads(MANIFEST.read_bytes()),":
            "arm_owner_evidence=active_arm_owner_verifier(arm_module)(P,G,json.loads(MANIFEST.read_bytes()),",
        "diagnostic_source_transition(),prepare_transition_exact()],":"diagnostic_source_transition(),prepare_transition_exact(),verify_observer32_trial()],",
    }
    for old,new in paths.items():
        once(old,new)
    start=source.index('    # Preserve the actual immutable owner')
    end=source.index("    for key in ('launch_root'",start)
    source=source[:start]+"""    owner = _read_bound(reference(MASTER_PATH.parent/'owner_binding.json'))
    runtime_ref = reference(Path(CASE['runtime_plan']))
    if (master.get('review_helper') != reference(REVIEWER) or owner.get('batch_plan') != MASTER_REF
            or owner.get('runtime_plan') != runtime_ref or owner.get('source_manifest') != reference(MANIFEST)):
        raise ValueError('frozen live observer reviewer or owner binding differs')
    transition = verify_observer32_trial()
    resume_ref = reference(ACTIVE_CONTINUATION)
    authorization = _read_bound(resume_ref)
    if (authorization['explicit_resume'] is not True or authorization['source_manifest'] != transition['before']
            or authorization['new_user_deadline'] is not None or authorization['timed_pause_request'] is not None
            or authorization['hardware_connected'] is not False or authorization['lift_tested'] is not False
            or authorization['automatic_resume'] is not False or authorization['legacy_resume'] != timed_pause['resume']):
        raise ValueError('explicit current user continuation evidence differs')
    for document in (master,_read_bound(runtime_ref)):
        if (document.get('arrival_source_plan') != transition['source_plan']
                or document.get('arrival_checks') != transition['offline_component']
                or document.get('arrival_input_capture_record') != transition['arrival_input_capture_record']
                or document.get('observer32_control_review') != transition['closed_prior_task']
                or document.get('loader_history_checks') != transition['loader_history_checks']
                or document.get('selected_single_factor') != OBSERVER_FACTOR
                or document.get('continuation') != resume_ref):
            raise ValueError('frozen current Observer32 trial evidence differs')
"""+source[end:]
    once("""    result['reviewer_owner_path_publication']=dict(
        kind='relative_case_owner_path_resolution_only',original_frozen_reviewer=reference(
            W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py'),
        actual_publication_reviewer=reference(Path(__file__)),
        immutable_master=MASTER_REF,case_original_reviewer_string=CASE['review_helper'],
        relative_path_base=str(W),master_modified=False,original_frozen_reviewer_modified=False,
        original32_check_call_asts_unchanged=True,physical_outcomes_modified=False)""",
        """    result['observer32_source_evidence']=verify_observer32_trial()
    result['reviewer_owner_path_publication']=dict(
        kind='observer32_owner_and_historical_provenance',original_frozen_reviewer=reference(
            W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py'),
        actual_publication_reviewer=reference(REVIEWER),immutable_master=MASTER_REF,
        case_reviewer_string=CASE['review_helper'],master_modified=False,
        original_frozen_reviewer_modified=False,original32_check_call_asts_unchanged=True)""")
    once("""            result[path]=archive
    return result


def retained_newly_changed_source""","""            result[path]=archive
    name = str(OBSERVER_WRITER)
    old = _read_bound(reference(OBSERVER_BASELINE_MANIFEST))
    if frozen.get(name) == old['canonical_source_sha256'][name]:
        result[name] = checked_path(_observer_archive())
    return result


def retained_newly_changed_source""")
    caller_text=SUPPORT.read_text()
    caller_text=caller_text.split('def caller_source_transition():',1)[1].split('\ndef arrival_checks_evidence():',1)[0]
    original_caller='def caller_source_transition():'+caller_text.rstrip()+'\n'
    scoped_caller=original_caller.replace('    from simulation_validation.arrival_capture_selection import record_for_current_runtime as observer_record',
        '    observer_record = _historical_observer_record')
    scoped_caller=scoped_caller.replace("==reference(path)['sha256']", "==_archived_observer_reference(path)['sha256']")
    scoped_caller=scoped_caller.replace('    return dict(transition,arrival_record=record_ref,perception_candidate_record=candidate_ref,',
        '    return dict(transition,arrival_record=record_ref,perception_candidate_record=candidate_ref,\n        retained_observer_archive=_observer_archive(),')
    assert original_caller != scoped_caller
    caller_bridge="""# Original historical caller transition; route only the obsolete observer byte
# identity to its declared archive. Current runtime evidence uses its own refs.
need = _historical_support.need
read = _historical_support.read
declared_delta = _historical_support.declared_delta
codec_current_binding = _historical_support.codec_current_binding
ARRIVAL_SOURCE = _historical_support.ARRIVAL_SOURCE
CALLER_SOURCE = _historical_support.CALLER_SOURCE

"""
    once('\n\nCOMPLETION_SOURCE =', '\n\n'+FRAGMENT.read_text()+'\n\n'+caller_bridge+scoped_caller+'\n\nCOMPLETION_SOURCE =')
    kept=check_calls(ORIGINAL.read_text())
    assert len(kept)==32 and kept==check_calls(BASE.read_text())==check_calls(source)
    ast.parse(source)
    with OUT.open('x') as stream:
        stream.write(source)
    print(json.dumps(dict(reviewer=reference(OUT),fragment=reference(FRAGMENT),
       baseline=reference(BASE),original=reference(ORIGINAL),check_call_ast_count=len(kept),
       check_call_ast_digest=sha256('\n'.join(kept).encode()).hexdigest(),
       executed=False,hardware_connected=False,canonical_sources_modified=False)))


if __name__=='__main__':
    main()
