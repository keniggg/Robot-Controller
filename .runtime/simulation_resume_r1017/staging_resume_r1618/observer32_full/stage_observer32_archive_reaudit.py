"""Stage a new-output, read-only re-review of archived R1650 evidence."""
import ast
from hashlib import sha256
import json
from pathlib import Path

D = Path(__file__).resolve().parent
OLD = D/'review_observer32_full_r1651.py'
NEW = D/'review_observer32_full_r1655.py'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OLD_SHA = 'd7f8e4adff67b01701d5ffff26dd0758baeb664b4c55a2b477b7e8149bcc11af'
OLD_RESULT_SHA = 'c6b898290fc1c9c518a168449382aac34fd17eaa943599cd55e35f3fbd7b3458'


def ref(path):
    return dict(path=str(path),sha256=sha256(path.read_bytes()).hexdigest())


def call_asts(source):
    return [ast.dump(n) for n in ast.walk(ast.parse(source)) if
        isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check']


def main():
    assert ref(OLD)['sha256']==OLD_SHA
    prior=ref(C/'runtime_review_r1651/results.json')
    assert prior['sha256']==OLD_RESULT_SHA and ref(C/'runtime_review_r1651/reviewer.py')['sha256']==OLD_SHA
    old=OLD.read_text(); source=old

    def once(a,b):
        nonlocal source
        assert source.count(a)==1,a
        source=source.replace(a,b)

    once('REVIEWER = Path(__file__).resolve()', '''REVIEWER = Path(__file__).resolve().with_name('review_observer32_full_r1651.py')
REAUDIT_REVIEWER = Path(__file__).resolve()
REAUDIT_OUTPUT = C/'runtime_review_r1655'
PRIOR_REVIEW = C/'runtime_review_r1651/results.json'
PRIOR_REVIEW_SHA = '%s'
PRIOR_REVIEWER_SHA = '%s' '''.rstrip()%(OLD_RESULT_SHA,OLD_SHA))
    once("if frozen.get(name) == old['canonical_source_sha256'][name]:",
        "if target.get(name) == old['canonical_source_sha256'][name]:")
    once("    out = args.output.absolute() if args.output else REVIEW_OUTPUT\n    if out!=REVIEW_OUTPUT:raise ValueError('review output must be this exact predeclared case output')",
        """    out = args.output.absolute() if args.output else REAUDIT_OUTPUT
    if out != REAUDIT_OUTPUT:
        raise ValueError('new corrected review output required')
    old_review_ref = reference(PRIOR_REVIEW)
    previous_review = _read_bound(old_review_ref)
    if (old_review_ref['sha256'] != PRIOR_REVIEW_SHA
            or reference(REVIEWER)['sha256'] != PRIOR_REVIEWER_SHA
            or reference(REVIEW_OUTPUT/'reviewer.py')['sha256'] != PRIOR_REVIEWER_SHA
            or previous_review.get('batch_plan') != MASTER_REF
            or previous_review.get('runtime_plan') != reference(RUNTIME_PLAN)
            or previous_review.get('task_output') != str(P)
            or previous_review.get('source_manifest') != reference(MANIFEST)
            or previous_review.get('review_error') != {'type':'NameError','message':"name 'frozen' is not defined"}
            or previous_review.get('cleanup_complete') is not True
            or len(previous_review.get('checks',{})) != 19
            or not all(v is True for v in previous_review['checks'].values())):
        raise ValueError('sealed original reviewer, stopped owner or interrupted audit identity differs')
    prior_cleanup = previous_review['cleanup']
    if ([row['unit'] for row in prior_cleanup] != [RENDER_UNIT,DISPATCH,BROKER]
            or any(row.get('error') or not inactive(row['after']) for row in prior_cleanup)
            or not inactive(previous_review['task_at_cleanup'])):
        raise ValueError('original owned cleanup receipt incomplete')
    for evidence in previous_review['evidence'].values():
        original = reference(evidence['original_path'])
        snapshot = checked_path(evidence['snapshot'])
        if (snapshot.parent != REVIEW_OUTPUT/'snapshots'
                or not Path(original['path']).is_relative_to(P)
                or original['sha256'] != evidence['original_sha256']
                or original['sha256'] != evidence['snapshot']['sha256']):
            raise ValueError('original task artifact or first review snapshot changed')""".replace(
                "not Path(original['path']).is_relative_to(P)", "P not in Path(original['path']).parents"))
    once("        actual_publication_reviewer=reference(REVIEWER),immutable_master=MASTER_REF,",
        "        actual_publication_reviewer=reference(REAUDIT_REVIEWER),immutable_master=MASTER_REF,")
    once("    documents = {}; raw_files = {}","""    result['reviewer_correction']=dict(
        original_failed_review=old_review_ref,original_frozen_reviewer=reference(REVIEWER),
        corrected_reviewer=reference(REAUDIT_REVIEWER),
        correction="archive resolver uses the requested historical manifest mapping 'target'",
        previous_reviewer_failure_preserved=True,original_artifact_and_snapshot_hashes_rechecked=True,
        original32_check_call_asts_unchanged=True,checks_reexecuted_as_read_only_review=True,
        physical_task_reexecuted=False,cleanup_reexecuted=False)
    documents = {}; raw_files = {}""")
    start=source.index('        owned = [(RENDER_UNIT')
    end=source.index('        result.update(display_before=display_before',start)
    source=source[:start]+"""        result['cleanup'] = prior_cleanup
        result['cleanup_complete'] = previous_review['cleanup_complete'] and inactive(task_at_cleanup)
        result['cleanup_reused_from_original_review'] = old_review_ref
"""+source[end:]
    # Keep acceptance calls, count and aggregate criteria exactly as before.
    assert len(call_asts(old))==32 and call_asts(old)==call_asts(source)
    assert ast.parse(source)
    with NEW.open('x') as handle:
        handle.write(source)
    doc=dict(schema=1,kind='read_only_review_correction_preparation',original_reviewer=ref(OLD),
        original_review=prior,corrected_reviewer=ref(NEW),correction_scope='historical observer archive name target',
        original32_check_call_ast_exact=True,observation_case='A',simulation_reexecuted=False,
        original_records_modified=False,already_verified_cleanup_receipt_retained=True,
        execution_started=False,ssd_written=False,review_output=str(C/'runtime_review_r1655'),
        invocation=['/usr/bin/python3','-B',str(NEW),'--case','A'])
    p=D/'REAUDIT_PREPARATION_R1655.json'
    with p.open('x') as handle:
        json.dump(doc,handle,indent=2);handle.write('\n')
    print(json.dumps(dict(reviewer=ref(NEW),preparation=ref(p))))


if __name__=='__main__':
    main()
