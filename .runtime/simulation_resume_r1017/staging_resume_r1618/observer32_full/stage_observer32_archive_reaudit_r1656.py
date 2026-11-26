"""Preserve both interrupted audits and correct historical and terminal routing."""
import ast
from hashlib import sha256
import json
from pathlib import Path

D = Path(__file__).resolve().parent
OLD = D/'review_observer32_full_r1655.py'
NEW = D/'review_observer32_full_r1656.py'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OLD_SHA = '3f76597541af08d88ab0d1a28f049665d5ab686d909d9a003412adc7e26fabc4'
OLD_RESULT_SHA = '29449de7952cdaec98d7368c28bd868521d0720d8a9cdeecdc44e1a435873984'


def ref(path):
    return dict(path=str(path),sha256=sha256(path.read_bytes()).hexdigest())


def calls(source):
    return [ast.dump(n) for n in ast.walk(ast.parse(source)) if
        isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check']


def main():
    assert ref(OLD)['sha256']==OLD_SHA
    prior=ref(C/'runtime_review_r1655/results.json')
    assert prior['sha256']==OLD_RESULT_SHA and ref(C/'runtime_review_r1655/reviewer.py')['sha256']==OLD_SHA
    old=OLD.read_text(); source=old

    def once(a,b):
        nonlocal source
        assert source.count(a)==1,a
        source=source.replace(a,b)

    once("REAUDIT_OUTPUT = C/'runtime_review_r1655'", """REAUDIT_OUTPUT = C/'runtime_review_r1656'
SECOND_REVIEW = C/'runtime_review_r1655/results.json'
SECOND_REVIEW_SHA = '%s'
SECOND_REVIEWER_SHA = '%s'"""%(OLD_RESULT_SHA,OLD_SHA))
    once("\n\nCOMPLETION_SOURCE =", """
# The historical affinity helper must follow the same archived caller binding.
# Its original predicate code and all other helper globals stay pinned.
affinity_source_transition = _same_code_runtime_clone(
    _historical_support.source_transition, caller_source_transition=caller_source_transition)


COMPLETION_SOURCE =""")
    once("    for evidence in previous_review['evidence'].values():", """    second_review_ref = reference(SECOND_REVIEW)
    second_review = _read_bound(second_review_ref)
    if (second_review_ref['sha256'] != SECOND_REVIEW_SHA
            or reference(SECOND_REVIEW.parent/'reviewer.py')['sha256'] != SECOND_REVIEWER_SHA
            or reference(REAUDIT_REVIEWER.with_name('review_observer32_full_r1655.py'))['sha256'] != SECOND_REVIEWER_SHA
            or second_review.get('batch_plan') != MASTER_REF
            or second_review.get('runtime_plan') != reference(RUNTIME_PLAN)
            or second_review.get('task_output') != str(P)
            or second_review.get('source_manifest') != reference(MANIFEST)
            or second_review.get('cleanup_reused_from_original_review') != old_review_ref
            or second_review.get('cleanup_complete') is not True
            or second_review.get('review_error') != {'type':'UnboundLocalError',
                'message':"local variable 'policy_launch' referenced before assignment"}
            or len(second_review.get('checks',{})) != 26
            or [key for key,value in second_review['checks'].items() if value is not True]
                != ['actual_dynamic_closure_finger_policy']
            or second_review.get('dynamic_closure_finger_policy',{}).get('errors')
                != ['ValueError: retained observer implementation changed']):
        raise ValueError('second sealed incomplete review identity differs')
    for evidence in previous_review['evidence'].values():""")
    once("        original_failed_review=old_review_ref,original_frozen_reviewer=reference(REVIEWER),",
        """        original_failed_review=old_review_ref,intermediate_failed_review=second_review_ref,
        original_frozen_reviewer=reference(REVIEWER),""")
    once('        correction="archive resolver uses the requested historical manifest mapping \'target\'",',
        """        corrections=[
            "archive resolver uses the requested historical manifest mapping 'target'",
            "original affinity lineage code resolves its caller through the declared historical Observer8 witness",
            "terminal audit loads its own policy documents inside its guarded block"],""")
    once("""        try:
            exit_plan_ref=reference(ENDPOINT_PLAN)""","""        try:
            # This gate must record its own outcome if the preceding check
            # fails before reading one of these independently available inputs.
            terminal_launch=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
            terminal_runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
            terminal_command=read('command.json',required=True)
            terminal_round_config=read('round_00/configuration_criteria.json',required=True)
            if not all(isinstance(item,dict) for item in (terminal_launch,terminal_runtime,terminal_command,terminal_round_config)):
                raise ValueError('terminal policy/command/round records absent')
            exit_plan_ref=reference(ENDPOINT_PLAN)""")
    start=source.index('        terminal_errors=[];terminal_evidence={}')
    end=source.index("        result['actual_terminal_handoff']",start)
    term=source[start:end]
    assert term.count('policy_launch')==2 and term.count('policy_runtime')==1
    assert term.count('run_command')==1 and term.count('round_configuration')==1
    term=term.replace('policy_launch','terminal_launch').replace('policy_runtime','terminal_runtime')
    term=term.replace('run_command','terminal_command').replace('round_configuration','terminal_round_config')
    term=term.replace("""            terminal_evidence.update(plan=exit_plan_ref""","""            if not finger_lineage or len(finger_lineage.get('transitions',[]))<3:
                raise ValueError('terminal historical source transition unavailable; see finger-policy audit')
            terminal_evidence.update(plan=exit_plan_ref""")
    source=source[:start]+term+source[end:]
    assert calls(old)==calls(source) and len(calls(source))==32
    t=ast.parse(source)
    assert ast.parse(old)
    with NEW.open('x') as handle:
        handle.write(source)
    doc=dict(schema=1,kind='read_only_review_correction_preparation',
        intermediate_reviewer=ref(OLD),intermediate_review=prior,corrected_reviewer=ref(NEW),
        original_review=ref(C/'runtime_review_r1651/results.json'),
        original_32_check_call_asts_exact=True,
        same_original_affinity_function_code=True,
        historical_caller_archive=ref(C/'observer32_source_plan_r1635/original_arrival_input_capture.py'),
        source_attribution_change='historical affinity function receives the archive-aware caller transition',
        terminal_check_documents_reloaded_independently=True,
        missing_terminal_lineage_fails_original_check=True,
        same_physical_and_diagnostic_acceptance_criteria=True,
        same_original_cleanup_receipt=True,reviewer_executed=False,no_ssd_writes=True,
        review_output=str(C/'runtime_review_r1656'),
        invocation=['/usr/bin/python3','-B',str(NEW),'--case','A'])
    p=D/'REAUDIT_PREPARATION_R1656.json'
    with p.open('x') as handle:
        json.dump(doc,handle,indent=2);handle.write('\n')
    print(json.dumps(dict(reviewer=ref(NEW),preparation=ref(p))))


if __name__=='__main__':
    main()
