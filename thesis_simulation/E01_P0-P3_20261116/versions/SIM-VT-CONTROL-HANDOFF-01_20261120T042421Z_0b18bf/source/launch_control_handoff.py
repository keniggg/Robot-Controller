"""Original isolation and a one-use launcher for the fixed-reference simulation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'source/worktree'
SETTLE=ROOT.parent/'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
POLICY=ROOT/'configs/control_handoff_policy.json'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(p):return json.loads(p.read_bytes())


def new(p,v):
    with p.open('x',encoding='utf-8') as f:f.write(json.dumps(v,ensure_ascii=False,indent=2)+'\n')


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('phase',choices=('preflight','hold','screenshots'))
    a.add_argument('--plan',action='store_true')
    a.add_argument('--preflight-receipt',type=Path)
    a.add_argument('--renderer',type=Path)
    a.add_argument('--pin',action='append',type=Path,default=[])
    args,rest=a.parse_known_args()
    if rest[:1]==['--']:rest=rest[1:]
    data=read(SETTLE/'audit/execution_source_manifest_v2.json')
    pins=data['canonical_source_sha256']
    paths=[*args.pin,Path(__file__).resolve()]
    paths += [p for p in WORK.rglob('*') if p.is_file()]
    paths += [p for d in ['models','evidence','configs','runtime/bin'] for p in (ROOT/d).rglob('*') if p.is_file()]
    if args.phase=='screenshots':
        assert args.renderer and args.renderer.resolve().parent==ROOT/'source'
        paths += [args.renderer]
        phase_args=[str(args.renderer),*rest]
        out=ROOT/'screenshots'
    else:
        assert not rest
        out=ROOT/'raw'/args.phase
        if args.phase=='hold':
            assert args.preflight_receipt is not None and args.preflight_receipt.parent==ROOT/'raw/preflight'
            paths += [args.preflight_receipt, ROOT/'raw/preflight/isolation_result.json']
        phase_args=['-m','simulation_validation.a_physics_worker','--research-control-handoff',str(POLICY),
                    '--handoff-run-id',ROOT.name+('_preflight' if args.phase=='preflight' else '_hold')]
        if args.phase=='preflight':
            phase_args.append('--research-control-handoff-check-only')
    for p in paths:
        p=p.resolve(strict=True); h=sha(p)
        if str(p) in pins:assert pins[str(p)]==h,str(p)
        pins[str(p)]=h
    lock=ROOT/'audit'/f'{args.phase}_source_manifest.json'
    if args.plan:
        new(lock,data)
    elif pins!=read(lock)['canonical_source_sha256']:
        raise RuntimeError('planned input or source digest changed')
    if args.phase=='hold' and not args.plan:
        proof=read(args.preflight_receipt)
        iso=read(ROOT/'raw/preflight/isolation_result.json')
        assert iso['passed'] and iso['sandbox']['private_namespace_verified']
        assert not iso['seccomp']['network_syscalls_permitted']
        assert not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])
        assert proof['status']=='CONTROL_HANDOFF_PREFLIGHT_PASS'
        assert proof['real_mj_step_calls']==0
        assert not out.exists()
        new(ROOT/'runs/one_hold_launch.json',dict(run_id=phase_args[-1],policy_sha256=sha(POLICY),
            preflight={'path':str(args.preflight_receipt),'sha256':sha(args.preflight_receipt)},
            iso_manifest_sha256=sha(lock), no_auto_retry=True, authorized_new_trials_max=1))
    budget=read(ROOT/'configs/runtime_budget.json')
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','plan' if args.plan else 'run',
        '--output',str(out),'--source-manifest',str(lock),'--storage-backend','ssd',
        '--cpus',','.join(map(str,budget['cpus'])),'--timeout-sec',str(budget['isolation_timeout_sec']),
        '--',*phase_args]
    return subprocess.run(cmd,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':raise SystemExit(main())
