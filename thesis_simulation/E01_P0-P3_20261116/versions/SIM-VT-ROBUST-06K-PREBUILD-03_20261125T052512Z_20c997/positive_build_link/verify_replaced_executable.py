"""Use a private read-only file mount to test the real fixture runner's pre-spawn digest gate."""
import json,subprocess,sys
from pathlib import Path
D=Path(__file__).resolve().parent;ROOT=D.parent

def main():
 out=D/'fixture/exec_replacement';out.mkdir(exist_ok=False)
 subject=ROOT/'counter_integration/build/register_fixture';replacement=Path('/usr/bin/true').resolve()
 code="""import sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from native_counter import run_fixture
try: run_fixture('normal',sys.argv[2],lambda *_: (_ for _ in ()).throw(AssertionError('UNEXPECTED_CALLBACK')))
except ValueError as exc:
 print(str(exc));sys.exit(0 if str(exc)=='FIXTURE_ELF_MISMATCH' else 4)
sys.exit(5)
"""
 argv=['/usr/bin/bwrap','--die-with-parent','--unshare-net','--unshare-pid','--ro-bind','/','/','--proc','/proc','--dev','/dev',
       '--bind',str(out),str(out),'--ro-bind',str(replacement),str(subject),'--','/usr/bin/python3','-I','-B','-c',code,str(ROOT/'counter_integration'),str(out/'case')]
 r=subprocess.run(argv,env={'LANG':'C.UTF-8','PATH':'/usr/bin:/bin'},stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=5)
 q={'status':r.returncode,'reason':r.stdout.strip(),'stderr':r.stderr,'substitute':'/usr/bin/true','production_modified':False,
   'gdb_launched':(out/'case/debugger.log').exists(),'native_child_launched':(out/'case/observer_receipt.json').exists()}
 (D/'fixture/29_actual_runner.json').write_text(json.dumps(q,indent=2)+'\n')
 assert r.returncode==0 and q['reason']=='FIXTURE_ELF_MISMATCH' and not q['gdb_launched']
if __name__=='__main__':main()
