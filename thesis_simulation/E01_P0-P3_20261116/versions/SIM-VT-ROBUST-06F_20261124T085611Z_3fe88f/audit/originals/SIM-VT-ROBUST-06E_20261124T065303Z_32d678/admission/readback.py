"""Independent structural and digest checks of the issued decision and fault index."""
from pathlib import Path
import sys,re,collections
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    m=rows(ROOT/'admission/matrix.csv');f=rows(ROOT/'tests/combined_faults.csv');d=read(ROOT/'admission/decision.json')
    assert [r['id'] for r in m]==list('ABCDEFGHIJKLMNO')
    assert [int(r['id']) for r in f]==list(range(1,26))
    assert collections.Counter(r['status'] for r in m)==d['counts'] and all(r['result']=='PASS' for r in f)
    assert not d['allow_application'] and not d['allow_execution'] and d['first_integration_budget_steps']==0
    raw=[]
    for r in m+f:raw.extend(json.loads(r['source_hashes']))
    raw+=d['source_binding']
    for p in raw:assert digest(ROOT/p['path'])==p['sha256'],p
    legacy=rows(source(D,'tests/20项回归覆盖.csv'));assert len(legacy)==20
    for a in legacy:assert digest(source(D,a['source']))==a['sha256'] and a['observed']=='PASS'
    for f in (ROOT/'reports').glob('P[578]_*.md'):
        for source_link in re.findall(r'\]\(([^)]+)\)',f.read_text()):
            assert (f.parent/source_link).is_file(),source_link
    res=dict(A_O=15,requested_fault_categories=25,historical_categories_reused=20,sha256_references_rechecked=len(raw),
        distinct_sources_in_new_matrixes=len({p['path'] for p in raw}),eligible=False,permitted_native_steps=0,result='PASS')
    if '--archive' in sys.argv:stamp('admission/readback.json',res)
    print(res)
if __name__=='__main__':main()
