"""Build/run the same ownership counter against a C++ lambda; inspect deps before executing it."""
from pathlib import Path
import csv
import hashlib
import json
import io
import subprocess

HERE=Path(__file__).resolve().parent
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def command(args):
    return subprocess.run(args,check=True,text=True,capture_output=True).stdout
def main():
    compiler=Path('/usr/bin/x86_64-linux-gnu-g++-9')
    output=HERE/'software_edge_fixture'
    args=[str(compiler),'-std=c++17','-O2','-fno-fast-math','-Wl,-z,relro,-z,now',str(HERE/'lock_fixture.cpp'),'-o',str(output)]
    command(args)
    dynamic=command(['readelf','-d',str(output)])
    linked=command(['ldd',str(output)])
    symbols=command(['nm','-D',str(output)])
    combined=(dynamic+linked+symbols).lower()
    forbidden=['mujoco','mj_step','libfcl','roscpp','serialport','realsense','yolo','native_zero','libcrypto','socket@']
    if any(s in combined for s in forbidden):
        raise SystemExit('unexpected fixture linkage')
    raw=command([str(output)])
    rows=list(csv.DictReader(io.StringIO(raw),fieldnames=['case','status']))
    if len(rows)!=10 or len(set(r['case'] for r in rows))!=10 or not all(r['status']=='PASS' for r in rows):
        raise SystemExit('fixture regression')
    (HERE/'lock_fixture_results.csv').write_text('case,status\n'+raw)
    receipt=dict(kind='SOFTWARE_SUBSTITUTE_CPP',n_cases=len(rows),cases=rows,native_mj_step_calls=0,
          production_grants_created=0,model_loads=0,actual_trial_count=0,
          sha256={p:sha(HERE/p) for p in ['edge_lock.hpp','lock_fixture.cpp','software_edge_fixture','test_edge_lock.py']},
          command=args,compiler_sha256=sha(compiler),elf_dynamic=dynamic,all_linked=linked,undefined_dynamic_symbols=symbols)
    (HERE/'lock_fixture_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    print(raw,end='')
if __name__=='__main__':main()
