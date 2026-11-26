"""Run the read-only entry on no ticket, wrong domain and a changed evidence index."""
import json,pathlib,subprocess,sys,tempfile,shutil
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def run(path,args):
    p=subprocess.run([sys.executable,'-B',str(path),*args],capture_output=True,text=True,cwd=path.parent)
    return p.returncode,json.loads(p.stdout)
def save(name,obj):
    (R/'admission'/name).open('x',encoding='utf8').write(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':
    rc,o=run(R/'prebuild_final_gate.py',[])
    assert rc==3 and o['status']=='BUILD_BLOCKED_NO_APPROVAL' and o['effective_budget']==0 and o['check']=='PASS',o
    bad,inv=run(R/'prebuild_final_gate.py',['--receipt',str(R/'tests/acceptance/2/fixture_signature.json')])
    assert bad==3 and inv['status']=='BUILD_BLOCKED_INVALID_APPROVAL' and inv['execution']=='DENY',inv
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp);shutil.copyfile(R/'prebuild_final_gate.py',p/'prebuild_final_gate.py')
        (p/'prebuild_final_gate').mkdir();(p/'prebuild_final_gate/evidence_pins.json').write_text('{"members":{}}')
        code,alt=run(p/'prebuild_final_gate.py',[])
        assert code==4 and alt['reason']=='PIN_INDEX' and alt['execution']=='DENY',alt
    save('final_gate_receipt.json',o);save('gate_negative_tests.json',{'fixture_signature':inv,'changed_pin_index':alt})
    print(o['status'],bad,code)
