"""Invoke a bounded archived-source offline worker in the original isolation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/'SIM-VT-STATE-BRIDGE-01_20261120T015318Z_72ccf9'
WT=ROOT/'runtime/worktree'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('label')
    a.add_argument('--plan',action='store_true')
    a.add_argument('--probe',type=Path,required=True)
    a.add_argument('--pin',type=Path,action='append',default=[])
    args, more=a.parse_known_args()
    if more[:1]==['--']:
        more=more[1:]
    assert args.label in ('mujoco_kinematics','original_state_v3','observed_state')
    pr=args.probe.resolve(strict=True)
    assert pr.parent==ROOT/'source'
    out=ROOT/'runs'/args.label
    budget=json.loads((ROOT/'configs/runtime_budget.json').read_bytes())
    p=PARENT/'audit/execution_source_manifest_v3.json'
    data=json.loads(p.read_bytes())
    locks=data['canonical_source_sha256']
    paths=[pr,Path(__file__).resolve(),*args.pin]
    paths += [x for x in WT.rglob('*') if x.is_file()]
    paths += [x for root in ('evidence','models','configs') for x in (ROOT/root).rglob('*') if x.is_file()]
    for file in paths:
        file=file.resolve(strict=True)
        digest=sha(file)
        assert str(file) not in locks or locks[str(file)]==digest,str(file)
        locks[str(file)]=digest
    manifest=ROOT/'audit'/f'{args.label}_source_manifest.json'
    if args.plan:
        with manifest.open('x',encoding='utf-8') as f:
            f.write(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    elif locks!=json.loads(manifest.read_bytes())['canonical_source_sha256']:
        raise ValueError('Preflight input digest changed for '+args.label)
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','plan' if args.plan else 'run',
          '--output',str(out),'--source-manifest',str(manifest),'--storage-backend','ssd',
          '--cpus',','.join(map(str,budget['cpu_affinity'])),'--timeout-sec',str(budget['timeout_s']),
          '--',str(pr),*more]
    return subprocess.run(cmd,cwd=WT,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
