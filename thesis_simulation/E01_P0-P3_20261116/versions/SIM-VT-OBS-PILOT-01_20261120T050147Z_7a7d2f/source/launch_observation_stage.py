"""Freeze and run an OBS-PILOT stage through the original isolation entry."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'source/worktree'
PREVIOUS=ROOT.parent/'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda:stream.read(1024*1024),b''):
            h.update(data)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def new(path,data):
    with path.open('x',encoding='utf-8') as handle:
        handle.write(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def ready(path):
    doc=read(path)
    return (doc.get('passed') is True and doc.get('sandbox',{}).get('private_namespace_verified') is True
        and doc.get('seccomp',{}).get('network_syscalls_permitted') is False
        and not any(doc.get(k) for k in ('source_changed','import_violations','boundary_attempts')))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase')
    parser.add_argument('--mode',required=True,choices=('plan','run'))
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--timeout',type=float,required=True)
    parser.add_argument('--cpus',default='0,1,2,3')
    parser.add_argument('--pin',type=Path,action='append',default=[])
    parser.add_argument('--require-isolation',type=Path,action='append',default=[])
    parser.add_argument('--preflight-receipt',type=Path)
    sep=sys.argv.index('--')
    args=parser.parse_args(sys.argv[1:sep]); child=sys.argv[sep+1:]
    if not args.phase.replace('_','').isalnum() or not child:
        raise ValueError('Choose a new labeled stage and explicit child')
    out=(ROOT/args.out).resolve()
    if ROOT not in out.parents:
        raise ValueError('Stage output must be inside the SSD version')
    lock=ROOT/'audit'/f'{args.phase}_source_manifest.json'
    launch=ROOT/'audit'/f'{args.phase}_launch_config.json'
    baseline=read(PREVIOUS/'audit/hold_source_manifest.json')
    # The old hold implementation is background evidence. New source overlays are pinned below.
    pins={k:v for k,v in baseline['canonical_source_sha256'].items() if PREVIOUS not in Path(k).parents}
    files=[Path(__file__),*args.pin,*args.require_isolation]
    files.extend(p for p in WORK.rglob('*') if p.is_file())
    for directory in ('configs','models','evidence','runtime','source/frozen_vision'):
        files.extend(p for p in (ROOT/directory).rglob('*') if p.is_file())
    if child[0] not in ('-m','-c'):
        files.append(Path(child[0]))
    for p in files:
        p=(ROOT/p).resolve(strict=True)
        value=digest(p)
        if str(p) in pins and pins[str(p)]!=value:
            raise ValueError('Frozen source differs: '+str(p))
        pins[str(p)]=value
    if args.phase=='physical':
        if len(args.require_isolation)<3 or not all(ready(ROOT/path) for path in args.require_isolation):
            raise ValueError('Physical launch requires successful preview, native and worker preflight isolation')
        if args.preflight_receipt is None:
            raise ValueError('Physical launch requires validated worker receipt')
        p=(ROOT/args.preflight_receipt).resolve()
        proof=read(p)
        if proof.get('status')!='OBSERVATION_PREFLIGHT_PASS' or proof.get('new_mj_steps')!=0:
            raise ValueError('Physical preflight receipt failed')
        pins[str(p)]=digest(p)
    frozen={'phase':args.phase,'output':str(out),'timeout':args.timeout,'cpus':args.cpus,'child':child}
    if args.mode=='plan':
        new(lock,{**baseline,'canonical_source_sha256':pins})
        new(launch,frozen)
    elif read(lock)['canonical_source_sha256']!=pins or read(launch)!=frozen:
        raise ValueError('Launch source/config differs from planned stage')
    if args.phase=='physical' and args.mode=='run':
        if out.exists():
            raise FileExistsError('Unique physical attempt already has output')
        new(ROOT/'runs/one_observation_launch.json',dict(**frozen,policy_manifest_sha256=digest(lock),
            authorized_attempts=1,no_auto_retry=True))
    argv=[sys.executable,'-B','-m','simulation_validation.isolation',args.mode,
        '--output',str(out),'--source-manifest',str(lock),'--storage-backend','ssd',
        '--cpus',args.cpus,'--timeout-sec',str(args.timeout),'--',*child]
    return subprocess.run(argv,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
