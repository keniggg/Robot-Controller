"""Offline prebuild review. Exit 3 = review ran, construction remains locked; 4 = evidence error."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parent
def read(name):
    return json.loads((ROOT/name).read_text(encoding="utf-8"))
def sha(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda:f.read(1024*1024),b""):h.update(block)
    return h.hexdigest()
def require(test,message):
    if not test:raise ValueError(message)
def prepare(mode,receipt=None,trust=None,pin=None):
    raw=(ROOT/'audit/precheck_pins.json').read_bytes()
    require(hashlib.sha256(raw).hexdigest()=='757eb9686993d943107f70b24483e9ab3d0754c931c418c40164e2d8bb1eb58c','PRECHECK_INDEX_IDENTITY')
    catalog=json.loads(raw)
    for name,expected in catalog['files'].items():
        p=ROOT/name
        require(p.resolve()==p and p.is_file() and sha(p)==expected,"PRECHECK_INPUT_CHANGED:"+name)
    # This previously inspected checker only hashes files, reads identities and checks the saved isolation receipt.
    cmd=[sys.executable,'-B',str(ROOT/'freeze_env/check.py')]
    if mode=='portable':cmd+=['--packaged']
    proc=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
    require(proc.returncode==0,'FROZEN_SCOPE_OR_TOOLCHAIN:'+proc.stdout[-300:]+proc.stderr[-200:])
    live=json.loads(proc.stdout)
    sys.path.insert(0,str(ROOT/'approval'))
    from integration import inspect
    approved=inspect(receipt,trust,pin)
    require(not approved['execution_enabled'] and all(x==0 for x in approved['effective_budget'].values()),'REVIEW_ENFORCEMENT')
    lock=subprocess.run([sys.executable,'-B',str(ROOT/'approval/review/execution_lock.py')],
                        cwd=ROOT,capture_output=True,text=True)
    lock_result=json.loads(lock.stdout)
    require(lock.returncode==77 and lock_result['request_id']==approved['request_id']
            and lock_result['decision']=='DENY' and not lock_result['dispatch']
            and lock_result['effective_build_budget']==lock_result['effective_temporary_steps']==0,
            'ARCHIVED_EXECUTION_LOCK')
    issues=read('tests/regression_summary.json')
    rows=issues['required_cases']
    require(len(rows)==20 and {r['id'] for r in rows}==set(range(1,21)) and all(r['pass'] is True for r in rows),'NEW_NEGATIVE_CONTROL_EVIDENCE')
    old=approved['old_28_tests']
    require(old['passed']==28 and old['rerun']==0,'ARCHIVED_APPROVAL_TEST_RECEIPT')
    env=read('ISOLATION_FINAL_CHECK.json');snap=read('SOURCE_FREEZE_FINAL.json')
    require(env['xml_model_loads']==0 and env['real_integrations']==0 and snap['actual_source_rows']==54,'SCOPE')
    cc=Counter(r['classification'] for r in read('certificates/binding_contracts.json'))
    require(dict(cc)=={'REUSABLE':2,'REBOUND_REQUIRED':5,'RECOMPUTE_REQUIRED':5,'INVALID_UNDER_NEW_IDENTITY':2},'CERTIFICATE_CONTRACT_COUNTS')
    for stage in ('model_structure','state_108','fcl_85','geometry_136','terminal_set','prefix_247','timing_493','inflight_986'):
        require('validators/'+stage+'_check.py' in catalog['files'],'MISSING_FROZEN_VALIDATOR:'+stage)
    reasons=['LIVE_COUNTER_AND_GRANT_NOT_BOUND_TO_REAL_BUILD_WORKER',
             'NO_QUALIFIED_POSITIVE_BUILD_ELF_IN_THIS_RELEASE']
    if approved['review_status']!='SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD':
        reasons.insert(0,'INDEPENDENT_BUILD_APPROVAL:'+approved['review_status'])
    return {'schema':'06K-PREBUILD-02/one-call/v1','mode':mode,'status':'BUILD_BLOCKED',
            'evidence_check':'PASS','source_check':live,'catalog_files':len(catalog['files']),
            'execution_lock_receipt':lock_result,'receipt_review_status':approved['review_status'],'new_required_controls':20,'old_tests_rerun':0,
            'certificate_classes':dict(cc),'reasons':reasons,'model_xml_loads':0,'model_xml_compiles':0,
            'real_mj_step_calls':0,'effective_compiler_temp_budget':0,'construction_enabled':False,'motion_permission':False}
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mode',choices=['host','portable'],default='host')
    ap.add_argument('--receipt',type=Path);ap.add_argument('--trust-record',type=Path)
    ap.add_argument('--trusted-record-sha256')
    args=ap.parse_args()
    try:
        out=prepare(args.mode,args.receipt,args.trust_record,args.trusted_record_sha256);rc=3
    except (OSError,ValueError,TypeError,KeyError,ImportError,RecursionError) as exc:
        out={'status':'BUILD_BLOCKED','evidence_check':'FAILED','reason':str(exc),
             'effective_compiler_temp_budget':0,'construction_enabled':False};rc=4
    print(json.dumps(out,ensure_ascii=False,indent=2))
    return rc
if __name__=='__main__':raise SystemExit(main())
