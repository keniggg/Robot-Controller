"""Read text and parse ASTs only; never execute/import an acceptance reviewer."""
import ast
import difflib
import hashlib
import json
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017';D=B/'staging_resume_r1618/loader_history_provenance'
base=B/'staging_resume_r1618/full_review/review_prepare_delivery_full_r1629_owner_path_fix.py'
original=base.read_text()
module=(D/'loader_history_provenance.py').read_text()
parsed=ast.parse(module)
function=next(node for node in parsed.body if isinstance(node,ast.FunctionDef)
    and node.name=='verify_historical_loader_import')
fragment=''.join(module.splitlines(True)[function.lineno-1:function.end_lineno])+'\n'
source=original.replace('\ndef verify_loader_checks(binding):\n','\n'+fragment+'\n\ndef verify_loader_checks(binding):\n')
# Every historical executable reference is derived from its execution's
# immutable manifest, then proved against live or explicitly archived bytes.
old="""    files=[reference(W/'simulation_validation'/name) for name in names]
"""
new="""    historical_executable_byte_proofs={}
    def historical_executable_ref(path):
        path=str(path);expected=active['canonical_source_sha256'].get(path)
        proof=verify_historical_loader_import(dict(path=path,sha256=expected,
            expected_sha256=expected,category='project'),active_ref,
            reference=reference,checked_path=checked_path,
            revision_archive_sources=revision_archive_sources)
        historical_executable_byte_proofs[path]=proof
        # This is the original historical logical source ref, not a claim
        # that the live path still stores those bytes. Proof gives custody.
        return dict(path=path,sha256=expected)
    files=[historical_executable_ref(W/'simulation_validation'/name) for name in names]
    historical_runner_ref=historical_executable_ref(LOADER_CHECK_RUNNER)
    historical_probe_ref=historical_executable_ref(LOADER_REAL_PROBE)
"""
assert source.count(old)==1;source=source.replace(old,new)
old="    for ref in [*files,reference(LOADER_CHECK_RUNNER),reference(LOADER_REAL_PROBE)]:"
new="    for ref in [*files,historical_runner_ref,historical_probe_ref]:"
assert source.count(old)==1;source=source.replace(old,new)
old="        and result.get('helper')==reference(LOADER_REAL_PROBE),"
new="        and result.get('helper')==historical_probe_ref,"
assert source.count(old)==1;source=source.replace(old,new)
old="""        actual_import_probe=dict(result=result_ref,isolation=probe_iso,processes=processes,calls=rows),
        unit_or_constructed_probe_is_not_world_success=True)
"""
new="""        actual_import_probe=dict(result=result_ref,isolation=probe_iso,processes=processes,calls=rows),
        historical_executable_byte_proofs=historical_executable_byte_proofs,
        historical_executable_records_are_not_live_path_claims=True,
        unit_or_constructed_probe_is_not_world_success=True)
"""
assert source.count(old)==1;source=source.replace(old,new)
old="""        verified={}
        for path in audits:
            audit=load_inside(reference(path),path)
"""
new="""        verified={};historical_source_proofs={}
        for path in audits:
            audit=load_inside(reference(path),path)
"""
assert source.count(old)==1;source=source.replace(old,new)
old="""                _require_review(sha==source.get('expected_sha256') and reference(p)['sha256']==sha,
                    'loader check actually imported different source bytes: '+p)
                if source.get('category')=='project':
                    _require_review(active['canonical_source_sha256'].get(p)==sha,
                        'loader check actual project import was not frozen: '+p)
                    verified[p]=reference(p)
                else:
                    _require_review(source.get('category')=='runner_bootstrap'
                        and output/'bootstrap' in Path(p).parents,
                        'unknown loader check import source category/root')
        return dict(isolation=iso_ref,command=command_ref,imports=[reference(p) for p in audits],
            actual_project_sources=verified)
"""
new="""                if source.get('category')=='project':
                    proof=verify_historical_loader_import(source,manifest_ref,
                        reference=reference,checked_path=checked_path,
                        revision_archive_sources=revision_archive_sources)
                    _require_review(active['canonical_source_sha256'].get(p)==sha,
                        'loader check actual project import was not frozen: '+p)
                    verified[p]=proof['verified_bytes']
                    historical_source_proofs[p]=proof
                else:
                    # Bootstrap copies are owned by the actual old execution;
                    # keep their original direct byte check and root boundary.
                    _require_review(sha==source.get('expected_sha256') and reference(p)['sha256']==sha,
                        'loader bootstrap actually imported different source bytes: '+p)
                    _require_review(source.get('category')=='runner_bootstrap'
                        and output/'bootstrap' in Path(p).parents,
                        'unknown loader check import source category/root')
        return dict(isolation=iso_ref,command=command_ref,imports=[reference(p) for p in audits],
            actual_project_sources=verified,historical_project_source_proofs=historical_source_proofs,
            historical_execution_manifest=manifest_ref,historical_checks_reexecuted=False,
            archived_bytes_do_not_qualify_changed_runtime_code=True)
"""
assert source.count(old)==1;source=source.replace(old,new)
def calls(text):
 return [ast.dump(n,include_attributes=False) for n in ast.walk(ast.parse(text))
  if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check']
assert len(calls(original))==32 and calls(original)==calls(source)
a={n.name:ast.dump(n,include_attributes=False) for n in ast.parse(original).body if isinstance(n,ast.FunctionDef)}
z={n.name:ast.dump(n,include_attributes=False) for n in ast.parse(source).body if isinstance(n,ast.FunctionDef)}
changed=[name for name in a if a[name]!=z.get(name)]
assert changed==['verify_loader_checks']
out=D/'review_prepare_delivery_full_r1629_loader_history_candidate.py';out.write_text(source)
patch=''.join(difflib.unified_diff(original.splitlines(True),source.splitlines(True),
 fromfile=str(base),tofile=str(out)))
(D/'reviewer_integration.patch').write_text(patch)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
receipt=dict(schema=1,kind='staged_archive_aware_loader_provenance_candidate',base=dict(path=str(base),sha256=sha(base)),
 helper=dict(path=str(D/'loader_history_provenance.py'),sha256=sha(D/'loader_history_provenance.py')),
 candidate=dict(path=str(out),sha256=sha(out)),patch=dict(path=str(D/'reviewer_integration.patch'),sha256=sha(D/'reviewer_integration.patch')),
 changed_existing_functions=changed,new_functions=['verify_historical_loader_import'],
 original32_check_call_ast_exact=True,syntax_parsed=True,tests_executed=False,reviewer_imported=False,
 services_changed=False,physical_steps=0,canonical_sources_edited=False,ssd_written=False,
 failed_original_review_unchanged=True,physical_contact_verdict_unchanged=True,
 archives_are_historical_byte_evidence_only=True,changed_runtime_qualification_inferred=False)
(D/'PREPARATION.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(receipt,ensure_ascii=False))
