"""Count each numbered assertion once. Development runs stay outside reported denominators."""
from pathlib import Path
import csv,json,hashlib
ROOT=Path(__file__).resolve().parents[1]
def read(p):return json.loads((ROOT/p).read_bytes())
def sha(p):return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def main():
    hr='tests/historical_replay.json';rt='tests/runtime_results.json';ao='tests/observer_results.json';wa='tests/parent_watch_results.json';cpp='one_shot_executor/native/lock_fixture_receipt.json'
    h=read(hr);r=read(rt);o=read(ao);w=read(wa);n=read(cpp)
    groups=[]
    def add(kind,label,p,t,path):
        assert p==t and p>0, label
        groups.append(dict(kind=kind,label=label,passed=p,total=t,source=path,sha256=sha(path)))
    add('historical','06F 数值与集合断言',h['numerical_assertions_rerun'],20,hr)
    add('historical','06F 封存软件结果回放',h['software_assertions_rerun_on_sealed_outcomes'],25,hr)
    add('new','06G 事务与故障注入',sum(x['passed'] for x in r['tests']),r['test_count'],rt)
    add('new','06G 独立审计与 STOP/HOLD',o['passed'],o['total'],ao)
    add('new','06G 父进程看门狗',sum(k['passed'] for k in w['cases']),w['total'],wa)
    add('new','06G C++ 单步锁',sum(c['status']=='PASS' for c in n['cases']),n['n_cases'],cpp)
    assert len({x['test_id'] for x in r['tests']})==len(r['tests'])
    assert set(range(1,26)).issubset({x['test_id'] for x in r['tests']})
    assert all(x['native_mj_step_calls']==0 for x in r['tests'])
    all_new=sum(x['total'] for x in groups if x['kind']=='new')
    summary=dict(groups=groups,passed_new=all_new,distinct_new_test_cases=all_new,historical=45,required_P5_covered=25,required_P5_total=25,
        coverage_definition='cases and specified obligations; no statement on line/branch coverage, physical independence or braking',
        development_runs_in_denominator=0,physical_trials=0,native_mj_step_calls=0)
    (ROOT/'tests/test_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    with (ROOT/'tests/P5_coverage.csv').open('w',encoding='utf-8-sig',newline='') as f:
        out=csv.writer(f);out.writerow(['requirement','name','passed','evidence','observed'])
        for x in sorted((x for x in r['tests'] if x['test_id']<=25),key=lambda x:x['test_id']):
            out.writerow([x['test_id'],x['name'],x['passed'],x['case_path'],json.dumps(x['observed'],ensure_ascii=False)])
if __name__=='__main__':main()
