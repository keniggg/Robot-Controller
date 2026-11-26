"""Join separately run software checks by their predeclared IDs; no tests are rerun."""
from collections import Counter
import hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
groups={'freeze_env/fault_tests.json':{1,2,3,4},'counter_link/fault_tests.json':{5,6,7,8,9,10,11,12,19},
        'tests/output_faults.json':{13,14,20},'validators/fault_tests.json':{15,16,17,18}}
names=['XML hash','STL hash','Toolchain identity','Compiler identity','Missing counter','Counter symbol substitution',
       'Second TryCompile step','Unknown data identity','Crash after reservation','Missing counter log',
       'Ledger write failure','Ledger rollback','Output hash mismatch','Output replaced',
       'Incomplete 108-slot state','No FCL evidence','Incomplete 85-pair set','Terminal set hash changed',
       'Parent disconnected','Independent public key missing']
results={};extras=[];raw={}
for n,ids in groups.items():
    b=(ROOT/n).read_bytes();raw[n]=hashlib.sha256(b).hexdigest()
    cases=json.loads(b)['cases'];found=set()
    for item in cases:
        i=item['id']
        if isinstance(i,str) and i.isnumeric():i=int(i)
        if i in ids and type(i) is int:
            if i in results:raise ValueError('duplicate case '+str(i))
            found.add(i)
            results[i]={'id':i,'test':names[i-1],'source':n,'expected':item['expected'],
                        'observed':item['observed'],'pass':item['pass']}
        else:extras.append({'id':i,'source':n,'pass':item['pass']})
    if found!=ids:raise ValueError('missing required cases '+str(ids-found))
if sorted(results)!=list(range(1,21)) or not all(x['pass'] is True for x in list(results.values())+extras):
    raise ValueError('incomplete new controls')
old=json.loads((ROOT/'approval/tests/lock_tests.json').read_bytes())
report={'schema':'06K-PREBUILD-02/fault-summary/v1','required_cases':[results[i] for i in sorted(results)],
        'new_required_cases_passed':20,'additional_controls':extras,'raw_receipt_sha256':raw,
        'historical_28':{'passed':old['passed'],'total':old['total'],'rerun_in_prebuild':0},
        'model_steps':0,'positive_builds':0}
with (ROOT/'tests/regression_summary.json').open('x',encoding='utf-8') as f:json.dump(report,f,ensure_ascii=False,indent=2)
