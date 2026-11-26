"""OS process and deadline tests. The process under observation is a Python socket fixture."""
import json
from pathlib import Path
import os
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from one_shot_executor.parent_watch import watch_child
from one_shot_executor import release

FIXTURE="""
import os,signal,socket,sys,time
s=socket.socket(fileno=int(os.environ['ROBUST06G_WATCH_FD']))
assert s.recv(64)==b'ARM_ONCE'
op=sys.argv[1]
if op=='closed': sys.exit(5)
if op=='late': time.sleep(15)
if op=='ignore_term': signal.signal(signal.SIGTERM,signal.SIG_IGN)
s.sendall(b'BAD' if op=='invalid_message' else b'PRE_LOCKED')
if op in ('hang','ignore_term'): time.sleep(15)
if op=='nonzero': sys.exit(3)
"""
def main():
    outputs=[]
    limits=json.loads((ROOT/'source_inputs/parent_watchdog_policy.json').read_bytes())
    policy=dict(limits,startup_ns=700000000,response_ns=90000000,term_grace_ns=40000000)
    with tempfile.TemporaryDirectory(dir=ROOT/'tests') as tmp:
        for op in ['normal','closed','late','hang','ignore_term','nonzero','invalid_message']:
            folder=Path(tmp)/op;folder.mkdir()
            receipt=watch_child([sys.executable,'-B','-c',FIXTURE,op],folder,policy,'synthetic', 'SOFTWARE_SUBSTITUTE')
            expect='PROCESS_EXITED_ZERO' if op=='normal' else 'BLOCKED'
            assert receipt['status']==expect and receipt['launches']==1 and not receipt['automatic_retry']
            if op=='ignore_term': assert receipt['child_returncode']==-9
            assert json.loads((folder/'WATCHDOG_EXIT.json').read_text())==receipt
            outputs.append(dict(case=op,expected=expect,passed=True,receipt=receipt))
    for arg,rc,expected in [([],0,'ZERO_NATIVE_BUDGET'),(['--ticket','missing-native-ticket'],4,'ZERO_NATIVE_BUDGET')]:
        cmd=[sys.executable,'-B','-m','one_shot_executor.parent_watch']+arg
        test=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
        receipt=json.loads(test.stdout)
        assert test.returncode==rc and receipt['child_launches']==0 and receipt['status']==expected
        outputs.append(dict(case='no_grant' if not arg else 'ticket_present_zero_budget',expected=expected,passed=True,receipt=receipt))
    assert release.NATIVE_BUDGET==0
    result=dict(mode='SOFTWARE_SUBSTITUTE_ONLY',total=len(outputs),passed=sum(r['passed'] for r in outputs),cases=outputs,physical_calls=0,
                test_clock_policy={'startup_ns':policy['startup_ns'],'response_ns':policy['response_ns'],'term_grace_ns':policy['term_grace_ns']},
                test_policy_scope='Synthetic-only shorter deadlines for negative process tests; real budget zero.')
    (ROOT/'tests/parent_watch_results.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
