"""Standard-library readback for the full Windows handoff and the compact review packet."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
def need(ok,reason):
    if not ok:raise ValueError(reason)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(root):
    def doc(n):return json.loads((root/n).read_bytes())
    s=doc('INTEGRATION_SCOPE.json')
    need(s['production_budget']==s['real_mj_step_calls']==s['real_xml_compiles']==0,'scope')
    rr=doc('tests/acceptance/0/parent_result.json');r=rr['counter_result']
    need(rr['status']=='COMPLETED_SOFTWARE_FIXTURE' and r['child_proofs_verified']==2 and r['admitted_entries']==r['normal_returns']==1 and r['actual_mj_step']==0,'fixture')
    a=doc('counter_integration/sdk_zero_only/receipt.json')
    need(len(a['registered'])==23 and a['hits']==[] and a['actual_step_body_entries']==0,'SDK')
    cases=doc('fault_injection/INTEGRATED_TEST_RESULTS.json')
    need(cases['passed']==43 and len(cases['cases'])==43 and all(c['pass'] for c in cases['cases']),'faults')
    for n,h in cases['raw_sources'].items():need(digest(root/n)==h,'suite source '+n)
    for c in cases['cases']:need(digest(root/c['raw'])==c['raw_sha256'],'raw case '+str(c['id']))
    rollback=doc(cases['cases'][35]['raw'])
    need(rollback['evidence']['fixture_replay_after_dual_store_restore'] and not rollback['evidence']['production_check']['allow'],'rollback')
    g=doc('requalification_orchestrator/STAGE_DEPENDENCY_GRAPH.json')
    need(len(g['nodes'])==11 and all(e['real_model_status']=='NOT_RUN' for e in g['stages']),'new model scope')
    m=doc('admission/final_matrix.json')
    need(len(m['rows'])==12 and m['decision']=='BUILD_BLOCKED_NO_APPROVAL','admission')
    for fig in doc('figures/figure_manifest.json')['figures']:
        for rec in fig['files']:need(digest(root/rec['path'])==rec['sha256'],'figure '+rec['path'])
        need(digest(root/fig['plot_script'])==fig['script_sha256'],'figure script')
    ref=doc('admission/final_gate_receipt.json');need(ref['status']=='BUILD_BLOCKED_NO_APPROVAL' and ref['execution']=='DENY','gate')
    full=(root/'prebuild_final_gate/evidence_pins.json').is_file()
    if full:
        proc=subprocess.run([sys.executable,'-B',str(root/'prebuild_final_gate.py')],cwd=root,capture_output=True,text=True)
        need(proc.returncode==3 and json.loads(proc.stdout)==ref,'full extracted gate')
    return {'status':'PASS','package':'full' if full else 'review','faults_verified':43,'real_sdk_sentinels':23,
            'fixture_only_enter_return':[1,1],'child_proofs':2,'off_guest_witness':'UNBOUND',
            'real_model_stages':0,'effective_budget':0,'gate_replayed':full}
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    print(json.dumps(verify(p.parse_args().root.resolve())))
