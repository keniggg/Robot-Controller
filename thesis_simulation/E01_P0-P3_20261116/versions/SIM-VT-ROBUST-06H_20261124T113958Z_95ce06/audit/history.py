"""Reexecute immutable 06G software cases and reevaluate 06F archived assertions."""
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
G=ROOT.parent/'SIM-VT-ROBUST-06G_20261124T103641Z_0bd430'
F=ROOT.parent/'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
RUN=ROOT/'audit/history_replay/runner06g'
def read(p):return json.loads(p.read_bytes())
def csvrows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def put(p,obj):p.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def run(name,args):
    p=subprocess.run(args,cwd=RUN,capture_output=True,env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1'))
    (RUN.parent/(name+'.log')).write_bytes(p.stdout+p.stderr)
    if p.returncode:raise RuntimeError(name+': '+p.stderr.decode(errors='replace')[-1800:])
def main():
    manifest={name:h for h,name in (line.split('  ',1) for line in (G/'SHA256SUMS').read_text().splitlines())}
    files=['source_inputs/'+s for s in ['freeze.json','initial.bin','parent_watchdog_policy.json']]
    for folder in ['one_shot_executor','authorization','post_step_audit','stop_hold','crash_protection']:
        files += [p.relative_to(G).as_posix() for p in (G/folder).rglob('*') if p.is_file() and (p.suffix in ['.py','.hpp','.cpp'] or p.parent.name=='frozen')]
    files+=['tests/'+s+'.py' for s in ['observer_tests','runtime_suite','parent_watch_tests']]
    for rel in sorted(set(files)):
        p=RUN/rel;p.parent.mkdir(exist_ok=True,parents=True)
        if sha(G/rel)!=manifest[rel]:raise ValueError(rel)
        if p.exists() and sha(p)!=manifest[rel]:raise ValueError('historical source changed: '+rel)
        shutil.copyfile(G/rel,p)
    put(RUN.parent/'sources.json',{k:manifest[k] for k in sorted(set(files))})
    py=[sys.executable,'-B']
    actions=[('06g_runtime',['tests/runtime_suite.py','--results','tests/runtime_results.json','--work','tests/runtime_cases','--normal','tests/runtime_normal']),
             ('06g_observer',['tests/observer_tests.py','--packet','tests/runtime_normal/ledger/by_trial/NORMAL']),
             ('06g_watch',['tests/parent_watch_tests.py']),('06g_lock',['one_shot_executor/native/test_edge_lock.py'])]
    for name,args in actions:
        done=RUN.parent/(name+'.ok')
        if not done.exists():run(name,py+args);done.write_text('PASS\n')
    for part in ['math','software']:
        run('06f_'+part,py+['-c',"import sys;from pathlib import Path;sys.path.insert(0,sys.argv[1]);import replay_parent as r;r.ROOT=Path(sys.argv[2]);r.run_part(sys.argv[3])",str(G/'audit'),str(RUN),part])
    old=csvrows(F/'fault_injection/all_assertions.csv')
    new=sum((csvrows(RUN/('tests/historical_'+k+'.csv')) for k in ['math','software']),[])
    assert len(new)==45 and {o['test']:o for o in new}=={o['test']:o for o in old}
    cases=[]
    for path,kind,ident,ok in [('tests/runtime_results.json','tests','test_id','passed'),('tests/observer_results.json','cases','id','passed'),('tests/parent_watch_results.json','cases','case','passed'),('one_shot_executor/native/lock_fixture_receipt.json','cases','case','status')]:
        rows=read(RUN/path)[kind];parents=read(G/path)[kind]
        assert len(rows)==len(parents)==len({str(r[ident]) for r in rows}) and {str(r[ident]) for r in rows}=={str(r[ident]) for r in parents}
        for r in rows:
            assert r[ok] in [True,'PASS']
            cases.append({'suite':path,'id':r[ident],'passed':True})
    assert len(cases)==153
    put(ROOT/'fault_injection/history.json',{'06G_software':len(cases),'06F_numerical':20,'06F_replay_on_sealed_outcomes':25,'cases_06G':cases,'cases_06F':[r['test'] for r in new],'real_steps':0,'historical_native_children_relaunched':0})
if __name__=='__main__':main()
