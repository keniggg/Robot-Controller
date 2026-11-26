"""Prepare a read-only reviewer publication correction; no task imports."""
import ast
import hashlib
import json
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
D=B/'staging_resume_r1618/full_review'
base=B/'review_prepare_delivery_full_r1629.py'
original=base.read_text()
assert hashlib.sha256(base.read_bytes()).hexdigest()=='0184e2411e55393fefe6d6580ac8d14d504bfffce6100d2e81ccf78d6a2d265e'
old="        review_helper=str(W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py'))"
new="        review_helper='.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py')"
assert original.count(old)==1
source=original.replace(old,new)
old="""    if any(CASE.get(k)!=v for k,v in expected.items()):
        raise ValueError('new single-case owner/path identities differ')
"""
new=old+"""    # Preserve the actual immutable owner's relative spelling and resolve it
    # against the workspace. The frozen reviewed helper remains the original
    #0184 artifact; this publication correction does not replace that artifact.
    original_review=W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py'
    declared_review=Path(CASE['review_helper'])
    resolved_review=(declared_review if declared_review.is_absolute() else W/declared_review).resolve()
    frozen_review=master.get('review_helper')
    if (resolved_review!=original_review or frozen_review!=reference(original_review)
            or frozen_review.get('sha256')!='0184e2411e55393fefe6d6580ac8d14d504bfffce6100d2e81ccf78d6a2d265e'
            or MASTER_REF['sha256']!='38e0232bf581d688b66f5713468d306d49d004e7588bfb628e016a06184562e7'):
        raise ValueError('relative case reviewer does not resolve to the exact frozen absolute reviewer/master')
"""
assert source.count(old)==1;source=source.replace(old,new)
old="    documents = {}; raw_files = {}"
new="""    result['reviewer_owner_path_publication']=dict(
        kind='relative_case_owner_path_resolution_only',original_frozen_reviewer=reference(
            W/'.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py'),
        actual_publication_reviewer=reference(Path(__file__)),
        immutable_master=MASTER_REF,case_original_reviewer_string=CASE['review_helper'],
        relative_path_base=str(W),master_modified=False,original_frozen_reviewer_modified=False,
        original32_check_call_asts_unchanged=True,physical_outcomes_modified=False)
    documents = {}; raw_files = {}"""
assert source.count(old)==1;source=source.replace(old,new)
def check_calls(text):
 return [ast.dump(node,include_attributes=False) for node in ast.walk(ast.parse(text))
  if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='check']
assert len(check_calls(source))==32 and check_calls(source)==check_calls(original)
oldfuncs={n.name:ast.dump(n,include_attributes=False) for n in ast.parse(original).body if isinstance(n,ast.FunctionDef)}
newfuncs={n.name:ast.dump(n,include_attributes=False) for n in ast.parse(source).body if isinstance(n,ast.FunctionDef)}
changed=[n for n in oldfuncs if oldfuncs[n]!=newfuncs[n]]
assert changed==['configure_case','main']
p=D/'review_prepare_delivery_full_r1629_owner_path_fix.py';p.write_text(source)
receipt=dict(schema=1,kind='read_only_reviewer_publication_correction',base=dict(path=str(base),
 sha256=hashlib.sha256(base.read_bytes()).hexdigest()),publication=dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()),
 immutable_master_sha256='38e0232bf581d688b66f5713468d306d49d004e7588bfb628e016a06184562e7',
 original_case_review_helper_string='.runtime/simulation_resume_r1017/review_prepare_delivery_full_r1629.py',
 case_string_preserved=True,resolved_relative_to=str(W),changed_functions=changed,
 original32_check_call_ast_exact=True,syntax_parsed=True,reviewer_imported=False,tests_executed=False,
 services_changed=False,physical_steps=0,canonical_sources_edited=False,ssd_written=False,
 original_reviewer_modified=False,master_modified=False)
(D/'OWNER_PATH_PUBLICATION.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(receipt,ensure_ascii=False))
