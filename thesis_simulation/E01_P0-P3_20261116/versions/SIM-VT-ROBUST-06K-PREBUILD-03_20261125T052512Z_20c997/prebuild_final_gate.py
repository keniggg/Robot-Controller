"""Offline review-only entry. It has no builder, debugger launch or integration operation."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent
INDEX_SHA256='07e714d60950484844f4dea008767586c296f4363bcefc90d56f12e08d953f90'
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
    return h.hexdigest()
def need(test,why):
    if not test:raise ValueError(why)
def doc(n):return json.loads((ROOT/n).read_bytes())
def audit(receipt=None,trust=None,pin=None):
    table=(ROOT/'prebuild_final_gate/evidence_pins.json').read_bytes()
    need(hashlib.sha256(table).hexdigest()==INDEX_SHA256,'PIN_INDEX')
    for name,expected in json.loads(table)['members'].items():
        p=ROOT/name
        need(p.is_file() and p.resolve()==p and sha(p)==expected,'ARTIFACT_IDENTITY:'+name)
    sys.path.insert(0,str(ROOT/'parent_supervisor'))
    from approval import formal
    checked=formal(receipt,trust,pin);need(checked['execution']=='DENY' and checked['effective_budget']==0,'APPROVAL_BOUNDARY')
    faults=doc('fault_injection/INTEGRATED_TEST_RESULTS.json')
    need([c['id'] for c in faults['cases']]==list(range(1,44)) and all(c['pass'] for c in faults['cases']),'P8')
    for c in faults['cases']:need(sha(ROOT/c['raw'])==c['raw_sha256'],'TEST_RAW:'+str(c['id']))
    sdk=doc('counter_integration/sdk_zero_only/receipt.json');need(sdk['status']=='REGISTERED_ZERO_BUDGET' and len(sdk['registered'])==23 and not sdk['hits'] and sdk['child_exit']==0,'SDK_REGISTRATION')
    normal=doc('tests/acceptance/0/parent_result.json')
    need(normal['counter_result']['child_proofs_verified']==2 and normal['counter_result']['normal_returns']==normal['counter_result']['admitted_entries']==1,'COUNTER')
    need(normal['child']['host_pid']!=normal['observer']['pid']!=normal['parent']['host_pid'],'OBSERVER')
    methods=doc('requalification_orchestrator/STAGE_DEPENDENCY_GRAPH.json')
    need(len(methods['nodes'])==11 and all(r['real_model_status']=='NOT_RUN' for r in methods['stages']),'ORCHESTRATOR')
    w=doc('witness/deployment.json')
    need(w['OFF_GUEST_WITNESS']=='UNBOUND' and w['accepted_formal_budget']==0,'WITNESS')
    summary=doc('INTEGRATION_SCOPE.json')
    fields=('real_xml_loads','real_xml_compiles','real_trycompile_calls','real_mj_step_calls','new_mjb','main_steps','formal_trials','motion','dispatch','hardware','rgbd','yolo','formal_grants')
    need(all(type(summary[k]) is int and summary[k]==0 for k in fields),'SCOPE')
    status={'NOT_FOUND':'BUILD_BLOCKED_NO_APPROVAL','TRUST_SOURCE_UNBOUND':'BUILD_BLOCKED_TRUST_UNBOUND',
            'SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD':'BUILD_BLOCKED_REVIEW_ONLY'}.get(checked['review_status'],'BUILD_BLOCKED_INVALID_APPROVAL')
    return {'status':status,'check':'PASS','receipt':checked,'effective_budget':0,'execution':'DENY','M0_M6':'HOLD',
        'counters':{k:summary[k] for k in fields},'new_fault_cases':len(faults['cases']),'real_sdk_stops_registered':len(sdk['registered']),
        'off_guest_witness':w['OFF_GUEST_WITNESS'],'new_model_qualification':'NOT_RUN','exit_code':3}
def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--receipt',type=Path);a.add_argument('--trust-record',type=Path);a.add_argument('--trusted-record-sha256')
    args=a.parse_args()
    try:
        result=audit(args.receipt,args.trust_record,args.trusted_record_sha256)
    except (KeyError,ValueError,TypeError,IndexError,ImportError,OSError,RecursionError) as e:
        result={'status':'BUILD_BLOCKED_EVIDENCE_ERROR','check':'FAIL','reason':str(e),'execution':'DENY','effective_budget':0,'exit_code':4}
    print(json.dumps(result,ensure_ascii=False,indent=2));return result['exit_code']
if __name__=='__main__':raise SystemExit(main())
