"""Build two fixed, zero-plant probes. Test identities are distinct from budget approval."""
import csv, json, os, re, subprocess, sys, time
from pathlib import Path
from profile_tools import audit, sha, D
def store(p,obj): p.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n')
dso=audit()
profile_path=D/'frozen_profile.json'
if not profile_path.exists(): store(profile_path,dso)
else: assert json.loads(profile_path.read_text())==dso
cc=['cc','-std=c11','-Wall','-Wextra','-Werror','-O0','-g','-fno-omit-frame-pointer','-fno-inline','-fno-pie','-no-pie','-Wl,-z,now']
for name, extra in [('fixture',[]),('frozen_probe',['-DFROZEN_LIBRARY="'+dso['frozen_library']+'"','-ldl'])]:
    exe=D/name
    if not exe.exists(): subprocess.run(cc+[str(D/(name+'.c'))]+extra+['-o',str(exe)],check=True)
asm=subprocess.check_output(['objdump','-d','--disassemble=fixed_caller',str(D/'fixture')],text=True)
m=re.search(r'callq?\s+[^\n]+<fixture_step>\n\s*([a-f\d]+):',asm)
assert m
pins={name:sha(D/name) for name in ['fixture','frozen_probe']}
pins['fixture_caller_return_pc']=int(m[1],16)
pins['fixture_disassembly']=asm
pins['cc_options']=cc
pins_path=D/'probe_identity.json'
if not pins_path.exists(): store(pins_path,pins)
else: assert json.loads(pins_path.read_text())==pins
cases={'quiet':('CLOSED',0,0,0), 'ok':('CLOSED',1,1,1), 'twice':('BLOCKED',2,1,1),'zero':('BLOCKED',1,0,0),
'main':('BLOCKED',1,0,0),'formal':('BLOCKED',1,0,0),'reuse':('BLOCKED',1,0,0),'wrong_caller':('BLOCKED',1,0,0),
'wrong_model':('BLOCKED',1,0,0),'raw_integrator':('BLOCKED',0,0,0),'crash':('BLOCKED',1,1,0),
'journal_fault':('BLOCKED',1,0,0),'fixed_dso_no_model':('CLOSED',0,0,0)}
if not re.fullmatch(r'attempt_\d+',sys.argv[1]): raise ValueError('attempt_N required')
target=D.parent/'tests/counter'/sys.argv[1]
target.mkdir(parents=True,exist_ok=False)
names=sys.argv[2:] or list(cases)
rows=[]
for case in names:
    expected=cases[case]
    out=target/case
    out.mkdir()
    log=out/'events.jsonl'
    cmd=['gdb','-nx','-q','-batch','-iex','set auto-load off','-x',str(D/'observe.py')]
    env={k:v for k,v in os.environ.items() if k in ('PATH','HOME','LANG','LC_ALL','TZ')}
    env.update(K06_PROBE_OUT=str(log),LC_ALL='C.UTF-8',PYTHONDONTWRITEBYTECODE='1')
    start=time.monotonic()
    try:
        proc=subprocess.run(cmd,cwd=str(D.parent),env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=20)
        (out/'gdb.log').write_bytes(proc.stdout); rc=proc.returncode
    except subprocess.TimeoutExpired as exc:
        (out/'gdb.log').write_bytes(exc.stdout or b''); rc=124
    recs=[json.loads(s) for s in log.read_text().splitlines()] if log.exists() else []
    final=next((r for r in recs if r['kind']=='FINAL'),{})
    cnt=final.get('counts',{})
    got=(final.get('result'),cnt.get('step_body_requests'),cnt.get('admitted_entries'),cnt.get('normal_returns'))
    details=bool(recs) and all(r['seq']==i for i,r in enumerate(recs,1))
    if case=='fixed_dso_no_model': details=details and any(r['kind']=='FROZEN_LIBRARY_BODY_SENTINELS_ARMED' and len(r['resolved_addresses'])==16 for r in recs)
    if case=='ok':
        a=next((r for r in recs if r['kind']=='BODY_ENTRY_REQUEST'),{})
        ret=next((r for r in recs if r['kind']=='NORMAL_RETURN'),{})
        details=details and a.get('entry_sim_time')==0.0 and ret.get('return_sim_time')==.002 and bool(a.get('stack')) and a.get('pid')==a.get('tid') and bool(a.get('process_instance'))
    if case=='crash': details=details and final.get('unmatched_entries')==1
    rows.append({'case':case,'expected':expected,'actual':got,'gdb_rc':rc,'fields_ok':bool(details),'pass':bool(details and rc==0 and got==expected),'reason':final.get('reason'),'elapsed_s':time.monotonic()-start})
store(target/'summary.json',rows)
for r in rows:print(r['case'],r['pass'],r['actual'],r['reason'])
sys.exit(0 if all(r['pass'] for r in rows) else 1)
