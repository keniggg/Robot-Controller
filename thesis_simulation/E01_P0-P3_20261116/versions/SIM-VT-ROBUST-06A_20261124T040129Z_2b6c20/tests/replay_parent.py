"""Rerun the 36+5+9 frozen test programs, all outputs in this version."""
import csv, json, subprocess, sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'controller_integration'))
from frozen import PREP,verify_prep,digest
names=['owner_tests.py','shadow_handoff_cases.py','measurement_cases.py']
verify_prep(*['tests/'+n for n in names],'source/shadow_handoff.py')
out=R/'tests/legacy_replay'
out.mkdir(exist_ok=False)
def invoke(args):
    r=subprocess.run([sys.executable,'-B']+args,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,check=True)
    return r.stdout
log=invoke([str(PREP/'tests'/names[0]),'--output',str(out)])
# Call each original shadow test directly: its --archive flag writes to the sealed parent.
script=PREP/'tests'/names[1]
api=__import__('runpy').run_path(str(script))
cases=[api['run'](n) for n in ['normal_single_commit','stop_between_prepare_and_commit','foreign_ticket','wrong_trial','wrong_step']]
(out/'shadow.json').write_text(json.dumps(cases,indent=2))
log+=invoke([str(PREP/'tests'/names[2]),'--receipt',str(out/'measurement.json')])
owner=json.loads((out/'owner_audit/test_summary.json').read_bytes())
ms=json.loads((out/'measurement.json').read_bytes())
assert (owner['scenarios'],owner['passed'],len(cases),len(ms['tests']))==(36,36,5,9)
assert all(x['result']=='PASS' for x in cases) and all(x['status']=='PASS' for x in ms['tests'])
(out/'programs.log').write_text(log)
(out/'result.json').write_text(json.dumps(dict(status='PASS',owner_tests=36,pending_tests=5,measurement_tests=9,
    program_hashes={n:digest(PREP/'tests'/n) for n in names},kind='rerun synthetic software',physics_steps=0),indent=2))
print('36 + 5 + 9 passed')
