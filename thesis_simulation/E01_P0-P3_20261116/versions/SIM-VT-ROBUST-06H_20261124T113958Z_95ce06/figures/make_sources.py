"""Bind all chart data to immutable local receipts. Times shown are software-fixture times."""
import json,hashlib
from pathlib import Path
from collections import Counter
ROOT=Path(__file__).resolve().parents[1]
DIR=ROOT/'figures/numerical_sources'
def obj(p):return json.loads((ROOT/p).read_bytes())
def sha(p):return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def add(i,name,title,subtitle,kind,plot,footnote,sources):
    v=dict(id=f'fig{i:02d}_{name}',title=title,subtitle=subtitle,kind=kind,plot=plot,footnote=footnote,
           sources={str(p):sha(p) for p in sources})
    (DIR/(v['id']+'.json')).write_text(json.dumps(v,ensure_ascii=False,indent=2)+'\n')
def main():
    base=Path('fault_injection/handshake/qualification_v2')
    normal=base/'normal/observer/witness'
    elog=normal/'events.jsonl';events=[json.loads(l) for l in (ROOT/elog).read_text().splitlines()]
    vals={k:v for e in events for k,v in e['payload'].items() if k.endswith('_ns')}
    fields=['prepared_ns','parent_ack_ns','ticket_verified_ns','final_gate_ns','step_enter_ns','step_return_ns','stop_latched_ns']
    stamps=[vals[k] for k in fields];assert stamps==sorted(stamps)
    add(1,'handshake','Parent and child handshake','One completed software fixture on the host monotonic clock','time',
        dict(labels=['Child prepared','Parent acknowledged','Ticket checked','Final deadline checked','Fixture entered','Fixture returned','STOP latched'],
        ms=[(t-stamps[0])/1e6 for t in stamps],axis='Elapsed time from PREPARED (ms)',raw_ns=dict(zip(fields,stamps))),
        'Measured fixture events. No latency bound for native integration or for Linux scheduling.',[elog,normal/'attestation.json'])
    ledger=next((ROOT/base/'normal/ledger/by_trial').iterdir()).relative_to(ROOT)
    b=obj(ledger/'BUDGET_RESERVED.json')
    add(2,'budget','One-time budget','Durable markers from the normal software fixture','diagram',dict(
        labels=['Attempt claimed','Trial and nonce consumed','Witness reserved','Child reserved edge','Final outcome'],
        details=['Exclusive global attempt recorded','Both persistent indices identify this ticket',
        'Separate witness registered the same edge',f"Fixture budget {b['budget_before']} to {b['budget_after']}",'Signed evidence and process exit recorded']),
        'The candidate has one compiled call site. The authorized native budget for this task is zero.',
        [base/'normal/ledger/EDGE_ATTEMPTED.json',ledger/'CONSUMED.json',normal/'reservation.json',ledger/'BUDGET_RESERVED.json',normal/'attestation.json'])
    add(3,'trust','Ed25519 roles and evidence','Role-specific fingerprints from the verified files','diagram',dict(
        labels=['Candidate release signer','Software witness','06G historical test key','Production issuer'],
        details=['Ed25519  '+sha('trust_anchor/release_candidate.pub')[:16]+'...  |  release manifest',
        'Ed25519  '+sha('trust_anchor/test_witness.pub')[:16]+'...  |  fixture events',
        '06G NORMAL only  |  Windows upload verified','No issuer key or approved trial supplied in the Windows package']),
        'Independent processes on the Ubuntu guest. Production authorization and off-guest custody are pending.',
        ['trust_anchor/release_candidate.pub','trust_anchor/test_witness.pub','audit/windows_input_receipt.json','trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json'])
    add(4,'final_gate','Final entry checks','Code paths of the candidate and observed wire-parser controls','diagram',dict(
        labels=['Private state','Parent confirmation','Revalidation','One-time reservation','Deadline and expiry','Candidate call site'],
        details=['Exact frozen state, references, owner and geometry','Kernel peer identity and bound GRANT1','Check 85 pairs, release, signer and ticket',
        'Persist exclusive entry marker before any possible call','Read monotonic clock and UTC expiry at entry','Compiled call count = 1; admitted calls = 0']),
        'Design and compiled artifacts. The final candidate requires a byte-matched binary model.',
        ['release_candidate/native/native.cpp','release_candidate/native/channel.cpp','release_candidate/native/receipt.cpp','fault_injection/native_wire/results.json'])
    cases=['crash_before_parent_ack','crash_after_parent_ack','crash_after_reserve','crash_after_entry','crash_after_return','crash_after_stop','post_audit_disk_failure']
    refs=[base/c/'observer/witness/failure.json' for c in cases];cl=[obj(p)['claim'] for p in refs]
    assert all(c['verdict']=='OUTCOME_UNKNOWN' and c['permanently_closed'] for c in cl)
    add(5,'crashes','Interrupted trials','Last independent event observed before permanent closure','diagram',
        dict(labels=['Before parent ACK','After parent ACK','After local reservation','After fixture entry','After fixture return','After STOP','Post-audit disk fault'],
        details=[f"{len(c['observed_events'])} events recorded  |  last: {c['observed_events'][-1].replace('NATIVE_STEP','FIXTURE')}" for c in cl],
        counts=[len(c['observed_events']) for c in cl]),'All seven signed outcomes remain unknown. The original trial stays consumed.',refs)
    seq=[e['monotonic_ns'] for e in events]
    add(6,'witness','Independent observer timeline','Seven signed events bound to the worker, parent and operating-system exit','time',
        dict(labels=[e['event'].replace('NATIVE_STEP','FIXTURE').replace('_',' ') for e in events],ms=[(v-seq[0])/1e6 for v in seq],
        raw_ns=seq,axis='Observer time from first event (ms)'), 'Fixture lifecycle. Parent wait status and the observed worker exit belong to this test only.',
        [elog,normal/'reservation.json',normal/'attestation.json',normal/'packet.json'])
    hs=base/'summary.json';target=Path('fault_injection/handshake/qualification_v2_targeted/summary.json')
    s1,s2,tr,wp=obj(hs),obj(target),obj('fault_injection/trust/results.json'),obj('fault_injection/native_wire/results.json');his=obj('fault_injection/history.json')
    controls=obj('trust_anchor/EXTERNAL_RELEASE_REVIEW.json')['negative_controls']
    passes=[s1['passed'],s2['passed'],tr['passed'],len([r for r in wp['cases'] if r['passed']]),sum(r['rejected'] for r in controls),his['06G_software'],his['06F_numerical'],his['06F_replay_on_sealed_outcomes']]
    totals=[s1['total'],s2['total'],tr['total'],len(wp['cases']),len(controls),153,20,25]
    add(7,'faults','Software qualification and historical checks','Completed assertions per suite; targeted repeats shown on their own line','counts',
        dict(labels=['Handshake, main batch','Handshake, targeted repeats','Observer and trust','Compiled wire protocol','Detached signature checks',
        '06G software regressions','06F numerical assertions','06F outcome replay'],total=totals,passed=passes,axis='Assertions meeting their expected result / attempted assertions'),
        'The three targeted runs used fresh software test identities. Bars do not represent independent physical trials.',
        [hs,target,'fault_injection/trust/results.json','fault_injection/native_wire/results.json','fault_injection/history.json','trust_anchor/EXTERNAL_RELEASE_REVIEW.json'])
if __name__=='__main__':main()
