"""Trace read-only entry probes from outside the new code working directory."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

F=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(F/'tools'))
from syscall_audit import summarize


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--name',default='entry_probes_r2');opts=parser.parse_args()
    old_cwd=F.parents[2]
    bad=Path('/tmp/RELOCATION_ENTRY_MUST_NOT_CREATE_20261027')
    if bad.exists():raise RuntimeError('negative probe path unexpectedly exists')
    jobs=[('prep_describe_from_project',F/'src/prep/run_offline_suite.py',['--describe'],0),
          ('passive_describe_from_project',F/'src/passive/run_offline_suite.py',['--describe'],0),
          ('worker_output_escape_rejected',F/'src/prep/worker_runner.py',['--test','test_relocation_paths.py','--output',str(bad)],78)]
    rows=[]
    for name,script,args,expected in jobs:
        prefix=F/'logs'/(opts.name+'__'+name);trace=str(prefix)+'.syscalls.log'
        argv=['/usr/bin/strace','-f','-qq','-yy','-s','256','-e','trace=open,openat,creat,write,pwrite64,writev,mkdir,mkdirat,rmdir,rename,unlink,unlinkat,chdir,execve,socket,connect,bind','-o',trace,
            '--',sys.executable,'-I','-B',str(script)]+args
        with Path(str(prefix)+'.stdout.log').open('xb') as out,Path(str(prefix)+'.stderr.log').open('xb') as err:
            result=subprocess.run(argv,cwd=str(old_cwd),env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdin=subprocess.DEVNULL,stdout=out,stderr=err)
        io=summarize(trace,old_cwd,F)
        passed=result.returncode==expected and not io['outside_persistent_writes'] and not io['actual_network_syscalls'] and not io['unresolved_relevant_lines']
        rows.append(dict(case_id='entry::'+name,argv=argv,cwd=str(old_cwd),returncode=result.returncode,expected_returncode=expected,passed=passed,io=io))
    if bad.exists():raise RuntimeError('output escape probe created a path')
    result=dict(status='passed' if all(r['passed'] for r in rows) else 'failed',cases=rows,negative_output_path_not_created=True)
    output=F/'checks'/(opts.name+'.json')
    if output.exists():raise RuntimeError('probe receipt already exists')
    output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    with (F/'logs/commands.jsonl').open('a',encoding='utf-8') as log:log.write(json.dumps(dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())]+sys.argv[1:],result=str(output),cwd=os.getcwd()))+'\n')
    print(json.dumps(dict(status=result['status'],cases=len(rows),actual_external_network_calls=0 if all(not r['io']['actual_network_syscalls'] for r in rows) else None)))
    return 0 if result['status']=='passed' else 1


if __name__=='__main__':raise SystemExit(main())
