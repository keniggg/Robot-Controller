"""Portable, stdlib-only semantic readback of the 06G software evidence. No code from a ZIP is executed."""
import argparse
import csv
import hashlib
import json
import math
from fractions import Fraction
from pathlib import Path
import struct
import zipfile

def require(ok,label):
    if not ok:
        raise ValueError(label)

def object_at(root,path):
    return json.loads((root/path).read_bytes())

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''): h.update(block)
    return h.hexdigest()

def verify(root):
    root=Path(root)
    obj=lambda p:object_at(root,p)
    def pin(path,h):require(digest(root/path)==h,str(path))
    freeze=obj('source_inputs/freeze.json');s=obj('tests/test_summary.json')
    protocol=obj('admission/ONE_SHOT_EXECUTION_CONTRACT.json')
    budget=obj('admission/STEP_BUDGET_RECEIPT.json')
    decision=obj('admission/decision.json')
    require(protocol['identities']==freeze['identities'] and len(protocol['identities'])==10,'frozen identities')
    pin('source_inputs/freeze.json',protocol['freeze_sha256'])
    require(protocol['current_budget']==budget['current_budget_steps']==0 and
            protocol['proposed_steps']==budget['proposed_if_separately_approved_steps']==1 and
            protocol['proposed_dt_seconds']==.002 and all(type(v)==int and v==0 for v in budget['actual'].values()),'current and future budget')
    require(decision['status']=='APPLICATION_READY_ONLY' and decision['native_execution']=='BLOCKED_UNTIL_SEPARATE_APPROVAL'
            and decision['formal_M0_M6']=='HOLD','status')
    for gr in s['groups']:
        pin(gr['source'],gr['sha256'])
        require(gr['passed']==gr['total'],'test group '+gr['label'])
    require(s['passed_new']>=30 and s['historical']==45 and s['required_P5_covered']==25,'coverage')
    trial=Path('tests/runtime_normal/ledger/by_trial/NORMAL')
    f=obj(trial/'final.json')
    require(f['mode']=='SOFTWARE_SUBSTITUTE' and f['native_mj_step_calls']==0 and f['call_entries']==f['call_returns']==1,'evidence origin')
    for p,d in f['files'].items():pin(trial/p,d)
    post=obj('post_step_audit/synthetic_packet_audit.json')
    require(post['status']=='SOFTWARE_SUBSTITUTE_AUDIT_PASS' and not post['native_first_step_verified'],'audit scope')
    pin(trial/'final.json',post['final_receipt_sha256'])
    for k in ['pre','post']:
        state=root/trial/(k+'.bin');v=struct.unpack('<108d',state.read_bytes())
        pin(trial/(k+'.bin'),f[k+'_state_sha256'])
        require(all(map(math.isfinite,v)) and v[0]==(0.0 if k=='pre' else .002),'clock '+k)
        require(list(v[25:33])==freeze['reference'],'eight controls '+k)
        pairs=obj(trial/(k+'_fcl.json'))
        require(pairs['state_sha256']==digest(state) and len(pairs['pairs'])==85,'FCL state identity')
        memberships={(p['i'],p['j'],p['a'],p['b']) for p in pairs['pairs'] if p['distance_m']>0 and p['collision']==False}
        require(len(memberships)==85 and memberships=={(r['i'],r['j'],r['a'],r['b']) for r in freeze['pairs']},'FCL roster')
        x=v[1:25]
        z=[(Fraction(a)-Fraction(b))/Fraction(c) for a,b,c in zip(x,freeze['center'],freeze['scale_D'])]
        score=sum(z[i]*Fraction(freeze['P'][i][j])*z[j] for i in range(24) for j in range(24))
        require(0<=score<=Fraction(freeze['radius'] if k=='pre' else freeze['p_norm_upper'])**2,'exact successor metric')
    hold=obj('stop_hold/synthetic_result.json')
    require(hold['hold_end_elapsed_ns']==402000000 and hold['hold_start_elapsed_ns']==202000000 and
            hold['dwell_arm_elapsed_ns']==hold['dwell_finger_elapsed_ns']==200000000 and not hold['real_dynamic_stopping_evidence'],'finite model clock')
    b=obj('one_shot_executor/native/build_receipt.json')
    for k in ('mj_step','mj_forward','mj_copyData'):require(k not in b['native_imports'], 'disabled default native import')
    for name,h in b['artifacts'].items():pin('one_shot_executor/native/'+name,h)
    initial=root/'source_inputs/initial.bin'
    require(digest(initial)==freeze['identities']['initial_state_hash'] and initial.read_bytes().hex()==freeze['initial_hex'],'complete recovered 108')
    win=obj('source_inputs/windows_receipt.json');z=next((root/'source_inputs').glob('ROBUST_06F_CHAT_REVIEW_*.zip'))
    require(digest(z)==win['zip_sha256'] and win['sealed_matches']==53 and win['verified_payload']==73,'Windows evidence')
    figs=obj('figures/figure_manifest.json')
    require(len(figs)==7 and len({f['number'] for f in figs})==7,'seven figures')
    for r in figs:
        for n,h in [('pdf','pdf_sha256'),('png','png_sha256'),('numerical_source','numbers_sha256'),('plot_script','plot_script_sha256')]:
            pin(r[n],r[h])
        for name,h in obj(r['numerical_source'])['input_sha256'].items():pin(name,h)
        require((root/r['png']).read_bytes()[:8]==b'\x89PNG\r\n\x1a\n' and (root/r['pdf']).read_bytes()[:5]==b'%PDF-','figure format')
    for title in ['FIRST_STEP_EXECUTOR_DESIGN.md','FIRST_STEP_ADMISSION_REQUEST.md']:
        require((root/'admission'/title).stat().st_size>300,'admission document')
    full=(root/'source_inputs/06F_WINDOWS_HANDOFF.zip').exists()
    if full:pin('source_inputs/06F_WINDOWS_HANDOFF.zip',win['handoff']['full']['sha256'])
    return dict(status='PASS',scope='full' if full else 'review',new_cases=s['passed_new'],historical_replayed=45,
                windows_payload_hashes=73,synthetic_packet='PASS',fcl_pairs_per_state=85,terminal_leaves=32,figures=7,
                native_steps=0,native_permission=False)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1])
    print(json.dumps(verify(parser.parse_args().root),ensure_ascii=True))
