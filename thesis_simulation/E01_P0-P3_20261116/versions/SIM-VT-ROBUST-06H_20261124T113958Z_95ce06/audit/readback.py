"""Offline verification for both extracted 06H packages. Requires Python 3 and cryptography.
No executor, subprocess or simulation module is imported.
"""
import argparse
import hashlib
import json
import struct
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
KEY_PIN='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08'
WITNESS_PIN='d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6'
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def must(test,explanation):
    if not test:raise ValueError(explanation)
def canon(v):return json.dumps(v,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode()
def verify(root):
    obj=lambda s:json.loads((root/s).read_bytes())
    mpath=root/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json';m=json.loads(mpath.read_bytes())
    env=obj('trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json')
    pub=root/'trust_anchor/release_candidate.pub';must(digest(pub)==KEY_PIN,'release signer fingerprint')
    must(digest(root/'trust_anchor/test_witness.pub')==WITNESS_PIN,'witness fingerprint')
    claim=env['claim']
    must(claim=={'domain':'SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1','purpose':'RELEASE_EVIDENCE_ONLY','manifest_sha256':digest(mpath)},'claim scope and digest')
    Ed25519PublicKey.from_public_bytes(pub.read_bytes()).verify(bytes.fromhex(env['signature_hex']),canon(claim))
    for p,h in m['members'].items():
        item=root/p
        must(root.resolve() in item.resolve().parents and item.is_file() and digest(item)==h,p)
    f=obj('inputs/freeze.json');identity=obj('audit/input_identity.json');contract=obj('admission/ONE_SHOT_RELEASE_CONTRACT.json')
    must(len(f['identities'])==10 and f['identities']==m['identities']==identity['identities'],'ten identities')
    must(digest(root/'inputs/initial.bin')==f['identities']['initial_state_hash'],'108-slot source')
    slots=struct.unpack('<108d',(root/'inputs/initial.bin').read_bytes())
    must(slots[0]==0 and list(slots[25:33])==f['reference']==contract['reference'],'time and row zero')
    must(len(f['pairs'])==85 and m['local_geometry']['pairs']==85,'FCL contract')
    must(m['terminal_proof']['successor_upper']==f['p_norm_upper']==0.03113479698499538
        and m['terminal_proof']['leaves']==32 and m['prefix_counts']==[247,493,986],'bound')
    for name,n in [('one_shot_build',1),('zero_budget_build',0)]:
        a=m['native_builds'][name]
        must(a['compiled_budget']==n and len(a['step_call_sites'])==n and digest(root/a['path'])==a['sha256'],'ELF '+name)
    inc=obj('atomic_preflight/qualification_receipt.json')
    must(inc['status']=='BLOCKED' and inc['corrected_release_native_preflight']=='NOT_RUN' and inc['proven_implicit_compiler_step_calls']==2,'corrected incident')
    for entry in inc['success_workers']:
        raw=obj(entry['raw_receipt'])
        must(digest(root/entry['raw_receipt'])==entry['raw_sha256'] and raw['match_108_before_after'] and raw['fcl_pairs']==85
            and raw['elf_sha256']!=m['native_builds'][raw['build']]['sha256'],'distinct build for historical native FCL')
    win=obj('audit/windows_input_receipt.json')
    must(win['entries']==214 and win['same_as_06G']==193 and win['release_06G']['NATIVE_PUBLIC_KEY'] is None,'Windows input')
    import sys
    sys.path.insert(0,str(root.resolve()))
    from independent_observer.verify import readback
    directory=root/'fault_injection/handshake/qualification_v2/normal/observer/witness'
    obs=readback(directory,root/'inputs/freeze.json',(root/'trust_anchor/test_witness.pub').read_bytes(),WITNESS_PIN)
    must(obs['verdict']=='SOFTWARE_SUBSTITUTE_WITNESSED' and obs['events']==7,'witness')
    history=obj('fault_injection/history.json')
    must(len(history['cases_06G'])==153 and history['06F_replay_on_sealed_outcomes']==25 and history['06F_numerical']==20,'historical regressions')
    budget=obj('admission/ZERO_BUDGET_RECEIPT.json');must(all(type(v)==int and v==0 for v in budget['application_actual'].values()) and budget['all_contexts_mj_step_minimum']>=2 and budget['whole_session_zero_step']=='FAIL','context-specific step accounting')
    d=obj('admission/decision.json')
    must(d['effective_steps']==0 and d['M0_M6']=='HOLD','decision')
    for row in obj('figures/manifest.json'):
        for item in row['files']:
            must(digest(root/item['path'])==item['sha256'],'figure '+item['path'])
    return {'status':'PASS','candidate_signature_verified':True,'manifest_members_checked':len(m['members']),
            'local_files_only':True,'host_library_hashes_verified_on_build_host_only':True,
            'admitted_edge_executed':False,'compiler_internal_steps_minimum':budget['all_contexts_mj_step_minimum'],'decision':d['status'],'effective_steps':0}
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True)
    print(json.dumps(verify(ap.parse_args().root),ensure_ascii=True))
