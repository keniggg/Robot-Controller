"""Portable, offline semantic checks for a handoff, following manifest verification."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct

TARGET='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
ELFS=['b57f897231db08679ae3a5c7a4dd58ae159b6660defdce6deccd417ce5f53a62',
      'ffb5fbafa44aaa2e7140a22721111b72fbea19a29076bb1ef3e7a3100be838fc']
def check(root):
    def j(name): return json.loads((root/name).read_text(encoding='utf-8'))
    def rows(name):
        with (root/name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    def require(value,name):
        if not value: raise ValueError(name)
    result=j('admission/decision.json'); audit=j('audit/input_identity.json')
    manifest=j('inputs/06H/release_candidate/RELEASE_CANDIDATE_MANIFEST.json')
    identity=j('final_elf_preflight/file_identity.json')
    require(len(manifest['members'])==audit['release_signed_members']==76,'signed file count')
    require(len(manifest['dependencies'])==audit['live_dependency_file_hash_matches']==19,'dependency pins')
    require(TARGET==result['expected_mjb_sha256']==identity['expected_mjb'],'MJB pin')
    for i,key in enumerate(('native_zero','native_one')):
        elf=identity['final_elf'][key]
        require(elf['sha256']==ELFS[i]==manifest['members'][elf['path'].split('inputs/06H/')[1]],key+' digest')
        require(elf['step_import']==bool(i) and len(elf['step_plt_call_sites'])==i and elf['loadModel_import'] and not elf['loadXML_import'],key+' call scopes')
    require(result['status']=='BLOCKED' and result['effective_step_budget']==0 and result['M0_M6']=='HOLD','scope')
    require(all(n==0 for n in result['actual_this_round'].values()),'round counters')
    require(audit['historical_06H']=={'all_contexts_steps_lower_bound':2,'exact_count':None,'primary_steps':0,'formal_trials':0},'historical scope')
    slots=rows('final_elf_preflight/frozen_slots.csv')
    data=b''.join(bytes.fromhex(s['signed_source_hex']) for s in slots)
    require(len(slots)==108 and len(data)==864 and [int(s['slot']) for s in slots]==list(range(108)),'layout')
    require(hashlib.sha256(data).hexdigest()==identity['source_state_sha']==manifest['identities']['initial_state_hash'],'state source hash')
    fingers=[struct.unpack('<d',bytes.fromhex(r['signed_source_hex']))[0] for r in slots if r['component']=='ctrl'][-2:]
    require(fingers==[-.02499,.02499],'finger command units')
    pairs=rows('same_state_fcl/pair_reference.csv')
    require(len(pairs)==85 and len({(x['body_a'],x['body_b']) for x in pairs})==85,'roster')
    require(all(not x['final_one_readback'] and not x['final_zero_readback'] for x in slots),'frozen reference table mixed with new observations')
    require(all(not x['final_one_observation_m'] and not x['final_zero_observation_m'] for x in pairs),'unmeasured static pairs')
    require(result['certificate_counts']==[247,493,986],'case counts')
    gates=rows('admission/matrix.csv')
    require(len(gates)==len({r['gate'] for r in gates})==15,'admission gates')
    for row in gates:
        actual=hashlib.sha256((root/row['evidence']).read_bytes()).hexdigest()
        require(actual==row['evidence_sha256'],'gate evidence digest '+row['gate'])
    figures=j('figures/manifest.json')
    require(len(figures['figures'])==8,'figure count')
    for figure in figures['figures']:
        for name,val in figure['artifacts'].items():
            if (root/name).is_file():
                require(hashlib.sha256((root/name).read_bytes()).hexdigest()==val,'figure binding '+name)
        require((root/figure['data']).is_file(),'figure numerical data')
    from check_scopes import check as check_scopes
    evidence=check_scopes(root,require)
    return dict(extended=evidence,status='PASS',release_members=76,dependency_pins=19,source_slots=108,reference_pairs=85,
                gates=len(gates),technical_figures=8,formal_authorization=False)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    print(json.dumps(check(p.parse_args().root)))
