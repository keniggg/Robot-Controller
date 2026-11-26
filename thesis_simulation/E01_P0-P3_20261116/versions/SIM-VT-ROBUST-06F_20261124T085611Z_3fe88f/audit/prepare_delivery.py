"""Prepare a read-only review inventory and retain original package/extraction verifier."""
import json
from common import *
files=set()
for r in rows(ROOT/'admission/matrix.csv'):files.update(json.loads(r['evidence']))
for r in rows(ROOT/'fault_injection/all_assertions.csv'):files.add(r['source'])
files.update(get(ROOT/'single_axis_preflight/evidence_index.json')['records'])
for d in ['reports','figures','admission','prefix_rebinding','single_axis_preflight','fault_injection','roundoff_joint_bounds','bias_force','implicitfast_error','strip5_branch_bound']:
    for p in (ROOT/d).rglob('*'):
        if p.is_file() and '__pycache__' not in p.parts and p.suffix in ['.png','.pdf','.csv','.py','.md','.json','.cpp']:files.add(p.relative_to(ROOT).as_posix())
for d in ['crb_analysis','terminal_invariance','phase2_data','watchdog','native_launcher_06f']:
    for p in (ROOT/d).iterdir():
        if p.is_file() and p.suffix in ['.py','.cpp','.json','.csv','.md']:files.add(p.relative_to(ROOT).as_posix())
for r in rows(ROOT/'figures/figure_manifest.csv'):
    files.update(get(ROOT/r['numbers'])['inputs'])
for p in ['audit/windows_supplement_receipt.json','audit/windows_supplement_members.csv','audit/任务原文.txt','audit/portable_verify.py','audit/readback.py','audit/originals_index.csv','audit/supplementary_runtime_inputs.csv','audit/originals_receipt.json','audit/ROBUST_06E_CHAT_REVIEW_20261124T084257Z_SUPPLEMENT.zip','crb_analysis/same_state_witnesses.npz','audit/readback_06f.json','figures/check_rebuild.py','figures/rebuild_receipt.json','experiment_manifest.json','SHA256SUMS','audit/review_members.json','admission/future_edge_review.json']:
    files.add(p)
put('audit/review_members.json',sorted(files))
d='strip5_branch_bound/full_inclusion.json';u=get(ROOT/d);r=get(ROOT/'admission/decision.json')
p=get(ROOT/'terminal_invariance/strip5_full_domain.json');fp=get(ROOT/'single_axis_preflight/receipt.json')
c=get(source('C','interval_transition/new_edges.json'))
assert c['source_state_sha256']==fp['identity']['initial_state_hash'] and c['path_sha256']==fp['identity']['bench_path_hash'] and c['steps'][0]['reference']==p['frozen_references'][0]
put('admission/future_edge_review.json',dict(type='DOCUMENTARY_PROPOSAL_ONLY',edge='row 0 frozen reference at the original private equilibrium; first 2 ms transition only, then exit',reference_index=0,reference_8=c['steps'][0]['reference'],
    archival_edge_sha256=digest(source('C','interval_transition/new_edges.json')),source_state_sha256=c['source_state_sha256'],bound_path_sha256=c['path_sha256'],source_model_sha256=c['model_sha256'],theorem_sha256=digest(ROOT/d),whole_state_fingerprint=fp['current_identity_receipt_sha256'],
    expected_q_at_end=c['steps'][0]['q1_enclosure'],expected_dq_at_end=c['steps'][0]['v1_enclosure'],expected_warm_center=c['steps'][0]['warmstart1'],time_domain='simulation, independent from monotonic process deadline',
    proposed_max_steps_for_independent_review=1,proposed_sim_seconds=.002,currently_permitted_steps=0,currently_permitted_sim_seconds=0,write_permission=False,retry_permitted=False,
    stop_conditions=['identity, CPU math backend, rollback or sensor/observer inconsistency','nonpositive clearance, new contact, solver warning or nonfinite state','missing or late feedback, stale receipt, missing owner or log persistence','reference changed, mismatched step/clock or numeric result outside registered enclosure','normal end after the first proposed step']))
put('experiment_manifest.json',dict(version=ROOT.name,protocol='SIM-VT-ROBUST-06F',source_protocol_sha=digest(ROOT/'audit/任务原文.txt'),parent_manifests={k:digest(v/'SHA256SUMS') for k,v in PARENTS.items()},
    supplement=get(ROOT/'audit/windows_supplement_receipt.json')['sha256'],terminal_definition=p['terminal_set_hash'],proof=digest(ROOT/d),frozen_identities=fp['identity'],native_engine_sha=u['abi_identity'],fcl_executable_sha=get(ROOT/'native_launcher_06f/build_receipt.json')['fcl_binary_sha256'],figure_manifest=digest(ROOT/'figures/figure_manifest.csv'),figure_rebuild=digest(ROOT/'figures/rebuild_receipt.json'),
    admission=digest(ROOT/'admission/decision.json'),future_application_hash=digest(ROOT/'admission/future_edge_review.json'),prefix_rebinding=digest(ROOT/'prefix_rebinding/final_binding.json'),review='local Ubuntu verification and portable offline review',limitations=r['future_application'],counts=r['actual']))
from readback import run
put('audit/readback_06f.json',run(ROOT))
src=source('E','audit/seal.py');text=src.read_text();a=text.index('def review(name):');b=text.index('def package(',a)
text=text[:a]+"""REVIEW=set(json.loads((ROOT/'audit/review_members.json').read_text(encoding='utf-8')))
def review(name):
    return name in REVIEW

"""+text[b:]
text=text.replace("inventory[index.name]=digest(index)","inventory[index.name]=digest(index)\n    if not REVIEW.issubset(inventory): raise ValueError('missing 06F review files '+str(sorted(REVIEW-set(inventory))))")
with (ROOT/'audit/seal.py').open('x',encoding='utf-8') as f:f.write(text)
