"""Archive both read-only checks and an isolated tampered-catalogue negative control."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT=Path(__file__).resolve().parents[1]
def run(file, *args):
    proc=subprocess.run([sys.executable,'-B',str(file),*args],cwd=file.parent,capture_output=True,text=True)
    try:
        out=json.loads(proc.stdout)
    except ValueError as exc:
        raise RuntimeError(proc.stderr) from exc
    return proc.returncode,out

def save(name,doc):
    with (ROOT/'audit'/name).open('x',encoding='utf-8') as f:
        json.dump(doc,f,indent=2,ensure_ascii=False);f.write('\n')

def main():
    receipts={}
    for mode in ('host','portable'):
        rc,d=run(ROOT/'prebuild.py','--mode',mode)
        if rc!=3 or d['evidence_check']!='PASS' or d['receipt_review_status']!='NOT_FOUND' or d['execution_lock_receipt']['decision']!='DENY':
            raise RuntimeError((rc,d))
        receipts['precheck_'+mode+'.json']=d
    with TemporaryDirectory() as scratch:
        tmp=Path(scratch)
        shutil.copyfile(ROOT/'prebuild.py',tmp/'prebuild.py')
        (tmp/'audit').mkdir()
        (tmp/'audit/precheck_pins.json').write_text('{"files":{}}')
        rc,d=run(tmp/'prebuild.py','--mode','portable')
        if rc!=4 or d.get('reason')!='PRECHECK_INDEX_IDENTITY' or d['construction_enabled']:
            raise RuntimeError((rc,d))
        receipts['precheck_integrity_negative.json']={'scope':'isolated substituted input index','exit_code':rc,'observation':d}
    for n,d in receipts.items():
        save(n,d)
    print(json.dumps({n:d.get('status',d.get('exit_code')) for n,d in receipts.items()}))

if __name__=='__main__':
    main()
