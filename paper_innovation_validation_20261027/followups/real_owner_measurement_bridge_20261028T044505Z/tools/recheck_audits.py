"""Reanalyse existing immutable traces; never rerun owner/device/application tests."""
from pathlib import Path
import sys
sys.dont_write_bytecode=True
sys.excepthook=lambda t,v,b: print(t.__name__+': '+str(v),file=sys.stderr)
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import offline_guard
offline_guard.install(ROOT/'checks')
import json,hashlib,time
from syscall_audit import summarize
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,obj):p.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def main():
    name=sys.argv[1] if len(sys.argv)>1 else 'kernel_reaudit'
    if not name.startswith('kernel_reaudit') or Path(name).name!=name:raise ValueError('new local audit name required')
    out=ROOT/'checks'/name;out.mkdir(exist_ok=False)
    cases={
        'terminated_readlink':('10 readlink("/usr",  <unfinished ...>) = ?\n10 +++ killed by SIGKILL +++\n',0,1,0,0),
        'reinterrupted_stat':('10 stat("/usr",  <unfinished ...>\n10 <... stat resumed> <unfinished ...>) = ?\n10 +++ killed by SIGKILL +++\n',0,1,0,0),
        'unknown_write_stays_blocked':('10 write(3</tmp/outside>, "x", 1 <unfinished ...>) = ?\n10 +++ killed by SIGKILL +++\n',1,0,0,0),
        'unterminated_read_stays_blocked':('10 readlink("/usr",  <unfinished ...>\n',1,0,0,0),
        'outside_completed_write_detected':('10 write(3</tmp/outside>, "x", 1) = 1\n',0,0,1,0),
        'unfinished_network_attempt_detected':('10 connect(3,  <unfinished ...>\n10 +++ killed by SIGKILL +++\n',1,0,0,1),
        'exit_is_nonreturning_then_confirmed':('10 exit_group(0) = ?\n10 +++ exited with 0 +++\n',0,0,0,0),
    }
    checks=[]
    for name,(content,pending,terminated,outside,network) in cases.items():
        path=out/(name+'.synthetic_trace');path.write_text(content)
        a=summarize(path,ROOT,ROOT)
        actual=[len(a[k]) for k in ('pending_unfinished_lines','terminated_readonly_syscalls','outside_persistent_writes','actual_network_syscalls')]
        assert actual==[pending,terminated,outside,network],(name,actual)
        checks.append(dict(name=name,passed=True,origin='synthetic_parser_fixture',expected=actual))
    rows=[]
    for round_name in ('targeted_r1','full_window_targeted','bridge_final'):
        p=ROOT/'runs'/round_name/'result.json';original=json.loads(p.read_text());commands=[]
        for c in original['commands']:
            a=summarize(c['trace'],c['cwd'],ROOT)
            passed=(c['returncode']==c['expected_returncode'] and not any(a[k] for k in ('outside_persistent_writes','actual_network_syscalls','unresolved_relevant_lines','pending_unfinished_lines')))
            entry=dict(name=c['name'],passed=passed,trace=c['trace'],trace_sha256=digest(Path(c['trace'])),
                returncode=c['returncode'],expected_returncode=c['expected_returncode'],
                actual_network_syscalls=a['actual_network_syscalls'],outside_persistent_writes=a['outside_persistent_writes'],
                unresolved_relevant_lines=a['unresolved_relevant_lines'],pending_unfinished_lines=a['pending_unfinished_lines'],
                terminated_readonly_syscalls=a['terminated_readonly_syscalls'])
            commands.append(entry)
        rows.append(dict(round=round_name,original_result=str(p),original_result_sha256=digest(p),original_success=original['success'],
            audited_success=all(c['passed'] for c in commands),application_tests=original['tests'],commands=commands))
    result=dict(scope='kernel trace reanalysis only; no test rerun; originals retained unchanged',
        parser_sha256=digest(ROOT/'tools/syscall_audit.py'),parser_cases=checks,rounds=rows,success=all(r['audited_success'] for r in rows))
    write(out/'result.json',result)
    print(json.dumps(dict(success=result['success'],parser_cases=len(checks),rounds=[dict(round=r['round'],passed=r['audited_success']) for r in rows])))
    return 0 if result['success'] else 1
if __name__=='__main__':raise SystemExit(main())
