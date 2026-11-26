"""Text/AST preparation only; does not import or execute either reviewer."""
import ast
import hashlib
import json
from pathlib import Path

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
D=B/'staging_resume_r1618/full_review'
base=B/'review_support_diagnostic_full_r1600.py'
original=base.read_text();source=original
replacements={
"import textwrap\n":"import textwrap\nfrom types import FunctionType\n",
"MASTER_PATH = C/'support_diagnostic_full_plan_r1595/criteria.json'":"MASTER_PATH = C/'prepare_delivery_full_plan_r1624/criteria.json'",
"MANIFEST = C/'source_manifest_r1592.json'":"MANIFEST = C/'source_manifest_r1621.json'",
"CODEC_SUPPORT = Path(__file__).with_name('support_diagnostic_trial_support_r1595.py')":"CODEC_SUPPORT = W/'.runtime/simulation_resume_r1017/prepare_delivery_trial_support_r1624.py'",
"sys.path.insert(0,str(Path(__file__).parent))":"sys.path.insert(0,str(W/'.runtime/simulation_resume_r1017'))",
"launch_root=str(C/'support_diagnostic_full_r1596')":"launch_root=str(C/'prepare_delivery_full_r1625')",
"link_root=str(C/'link_r1597'),render_root=str(C/'render_task_r1598')":"link_root=str(C/'link_r1626'),render_root=str(C/'render_task_r1627')",
"task_name='support_diagnostic_full_r1599',task_unit='simulation-support-diagnostic-full-r1599.service'":"task_name='prepare_delivery_full_r1628',task_unit='simulation-prepare-delivery-full-r1628.service'",
"render_unit='simulation-render-data-r1598.service',review_output=str(C/'runtime_review_r1600')":"render_unit='simulation-render-data-r1627.service',review_output=str(C/'runtime_review_r1629')",
"runtime_plan=str(C/'support_diagnostic_full_plan_r1595/runtime_criteria.json')":"runtime_plan=str(C/'prepare_delivery_full_plan_r1624/runtime_criteria.json')",
"review_helper=str(W/'.runtime/simulation_resume_r1017/review_support_diagnostic_full_r1600.py')":"review_helper=str(W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py')",
"master['selected_single_factor']==launch['selected_single_factor']=='support_diagnostic_codec_only'":"master['selected_single_factor']==launch['selected_single_factor']=='prepare_delivery_candidate_only'",
"master['continuation']==launch['continuation']==reference(C/'continue_r1578/authorization.json')":"master['continuation']==launch['continuation']==reference(C/'continue_r1618/authorization.json')",
"C/'performance_r1601/results.json'":"C/'performance_r1630/results.json'",
"C/'support_diagnostic_absolute_budget_plan_r1595/criteria.json'":"C/'prepare_delivery_budget_r1624/criteria.json'",
"C/'performance_r1601/samples.jsonl'":"C/'performance_r1630/samples.jsonl'",
}
for before,after in replacements.items():
 if source.count(before)!=1:raise ValueError('non-unique replacement: '+before)
 source=source.replace(before,after)
import_line=next(line for line in source.splitlines() if line.startswith('from support_diagnostic_trial_support_r1595 import '))
# Keep the historical transition/qualification definitions in their original
# module globals. Only actual current-run clock/codec functions need SOURCE1621.
source=source.replace(import_line,import_line+'''
from prepare_delivery_trial_support_r1624 import prerequisite_records as codec_prerequisites, prepare_delivery_source_transition


def _same_code_runtime_clone(original, **updates):
    environment=dict(original.__globals__)
    environment.update(updates)
    clone=FunctionType(original.__code__,environment,original.__name__,original.__defaults__,original.__closure__)
    clone.__kwdefaults__=original.__kwdefaults__
    clone.__annotations__=dict(original.__annotations__)
    if clone.__code__ is not original.__code__:
        raise ValueError('runtime audit clone changed original function code')
    return clone


_historical_actual_clock_publication_binding=actual_clock_publication_binding
_historical_actual_codec_evidence=actual_codec_evidence
actual_clock_publication_binding=_same_code_runtime_clone(
    _historical_actual_clock_publication_binding,SOURCE=MANIFEST)
actual_codec_evidence=_same_code_runtime_clone(
    _historical_actual_codec_evidence,SOURCE=MANIFEST,prerequisite_records=codec_prerequisites)
''')
old="affinity_source_transition(),clock_source_transition()],"
assert source.count(old)==1
source=source.replace(old,"affinity_source_transition(),clock_source_transition(),diagnostic_source_transition(),prepare_transition_exact()],")
old="""            result[path]=archive
    return result


def retained_newly_changed_source"""
new="""            result[path]=archive
    prepare=prepare_transition_exact()
    predecessor=json.loads(checked_path(prepare['previous_source']).read_bytes())['canonical_source_sha256']
    for path,ref in prepare['archive'].items():
        if target.get(path)==predecessor.get(path):
            archive=checked_path(ref)
            if ref['sha256']!=target[path]:
                raise ValueError('exact PREPARE predecessor archive differs: '+path)
            result[path]=archive
    return result


def retained_newly_changed_source"""
assert source.count(old)==1;source=source.replace(old,new)
# Exact archive resolution is a custody adaptation, not a predicate waiver.
old="""        candidate=(archived or {}).get(path,Path(path))
        verified[path]=reference(candidate)
"""
new="""        candidate=(archived or {}).get(path,Path(path))
        if reference(candidate)['sha256']!=new[path]:
            historical=revision_archive_sources(after,reference=reference,checked_path=checked_path)
            if path in historical and reference(historical[path])['sha256']==new[path]:
                candidate=historical[path]
        verified[path]=reference(candidate)
"""
assert source.count(old)==1;source=source.replace(old,new)
fragment=(D/'prepare_delivery_audit_fragment.py').read_text()
source=source.replace('\ndef main():\n','\n'+fragment+'\n\ndef main():\n')
old="        required_missing = any(x['required'] for x in result['missing']) or any(x['required'] for x in result['parse_errors'])"
new="""        # The added PREPARE witness is independent of the unchanged32 calls below.
        try:
            result['prepare_delivery_actual_evidence']=actual_prepare_delivery_evidence(read,actual_config,graph_config,graph)
        except Exception as exc:
            result['prepare_delivery_actual_evidence']=dict(passed=False,
                error=type(exc).__name__+': '+str(exc),original32_predicates_unchanged=True,
                physics_advanced_by_reviewer=0,configured_only_is_not_acceptance=True)
"""+old
assert source.count(old)==1;source=source.replace(old,new)
old="""            whole_task_causal_speedup_claimed=False,real_time_performance_accepted=False)
    except Exception as exc:"""
new="""            whole_task_causal_speedup_claimed=False,real_time_performance_accepted=False)
        result['prepare_delivery_candidate_full_phase_passed']=(
            result['support_diagnostic_codec_contrast']['passed']
            and result['prepare_delivery_actual_evidence'].get('passed') is True)
        result['prepare_delivery_genuine_lag_repair_full_phase_demonstrated']=(
            result['prepare_delivery_candidate_full_phase_passed']
            and result['prepare_delivery_actual_evidence'].get('genuine_delivery_lag_repair_triggered') is True)
        result['prepare_delivery_reviewer_derivation']=dict(
            original_reviewer=reference(W/'.runtime/simulation_resume_r1017/review_support_diagnostic_full_r1600.py'),
            original_check_count=32,original_check_call_asts_unchanged=True,
            historical_support_source_manifest=reference(PREPARE_PREDECESSOR),current_runtime_source_manifest=reference(MANIFEST),
            actual_clock_same_code_clone=(actual_clock_publication_binding.__code__ is _historical_actual_clock_publication_binding.__code__),
            actual_codec_same_code_clone=(actual_codec_evidence.__code__ is _historical_actual_codec_evidence.__code__),
            historical_helper_globals_mutated=False,old_audits_rewritten=False)
    except Exception as exc:"""
assert source.count(old)==1;source=source.replace(old,new)
# Preserve exact AST structure of every original check(name,expression,reason).
def checks(text):
 return [ast.dump(node,include_attributes=False) for node in ast.walk(ast.parse(text))
  if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='check']
oldchecks,newchecks=checks(original),checks(source)
assert len(oldchecks)==len(newchecks)==32 and oldchecks==newchecks
ast.parse(source)
output=D/'review_prepare_delivery_full_r1629.py'
output.write_text(source)
sha=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()
receipt=dict(schema=1,kind='prepared_reviewer_derivative_only',base=dict(path=str(base),sha256=sha(base)),
 staged=dict(path=str(output),sha256=sha(output)),intended_installed_path=str(B/output.name),
 original_check_call_count=32,original_check_call_ast_exact=True,syntax_parsed=True,
 tests_executed=False,reviewer_imported=False,services_changed=False,physical_steps=0,
 canonical_sources_edited=False,ssd_written=False,
 runtime_function_clones=['actual_clock_publication_binding','actual_codec_evidence'],
 historical_function_globals_unchanged=True,
 new_acceptance_field='prepare_delivery_candidate_full_phase_passed',
 repair_trigger_field='prepare_delivery_genuine_lag_repair_full_phase_demonstrated',
 source_transition='exact3 wiring +1 candidate, predecessor1592 archived at original bytes',
 old32_acceptance_not_replaced=True)
(D/'PREPARATION.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(receipt,ensure_ascii=False))
