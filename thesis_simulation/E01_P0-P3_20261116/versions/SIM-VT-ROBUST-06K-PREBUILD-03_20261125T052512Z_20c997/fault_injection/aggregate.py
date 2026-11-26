"""One row per declared cross-component fault. Counts never sum development reruns."""
import csv,hashlib,json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    specs=[('tests/acceptance/results.json','parent and handshake',{1,2,3,4,5,6,7,8,9,10,24,25,26,27,40,41,42,43}),
      ('counter_integration/tests.json','counter and ELF',{11,12,13,14,15,16,17,18,28,29,30}),
      ('persistent_ledger/tests.json','transaction and witness',{19,20,21,22,23,31,32,33,34,35,36}),
      ('requalification_orchestrator/tests.json','output and requalification',{37,38,39})]
    rows=[];sources={}
    for n,group,ids in specs:
        p=R/n;src=json.loads(p.read_bytes());sources[n]=sha(p)
        picked=[c for c in src['cases'] if c['id'] in ids]
        if {c['id'] for c in picked}!=ids or len(picked)!=len(ids):raise ValueError('missing or duplicate '+n)
        for c in picked:
            raw=R/c['raw']
            if not c['pass'] or not raw.is_file():raise ValueError('failure '+str(c['id']))
            rows.append(dict(c,group=group,source=n,raw_sha256=sha(raw)))
    rows.sort(key=lambda c:c['id'])
    assert [c['id'] for c in rows]==list(range(1,44))
    doc={'cases':rows,'raw_sources':sources,'required':40,'additional':3,'passed':43,'old_28_and_20_rerun':0,
         'interpretation':'pass means the registered software expectation was observed; case 36 demonstrates replay after dual-store rollback','formal_grants':0}
    with (R/'fault_injection/INTEGRATED_TEST_RESULTS.json').open('x') as f:json.dump(doc,f,ensure_ascii=False,indent=2);f.write('\n')
    cols=['id','name','group','expected','observed','pass','raw','raw_sha256']
    with (R/'fault_injection/INTEGRATED_TEST_RESULTS.csv').open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
        for c in rows:w.writerow({k:json.dumps(c[k],ensure_ascii=False) if isinstance(c[k],dict) else c[k] for k in cols})
if __name__=='__main__':main()
