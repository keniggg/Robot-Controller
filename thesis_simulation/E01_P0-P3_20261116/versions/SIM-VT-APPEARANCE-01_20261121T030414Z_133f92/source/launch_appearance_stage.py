"""Freeze and run an APPEARANCE-01 stage through the original isolation entry."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'source/worktree'
PREVIOUS=ROOT.parent/'SIM-VT-OBS-PILOT-02_20261120T104108Z_44b290'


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


def zero_launch_proven(out):
    isolated = read(out/'isolation_result.json')
    if not isolated['sandbox']['private_namespace_verified'] or any(
            isolated[k] for k in ('source_changed','import_violations','boundary_attempts')):
        return False
    result = out/'observation_result.json'
    boot = out/'bootstrap_or_worker_exception.json'
    if result.is_file():
        value = read(result)
        return value.get('new_mj_steps') == 0 and value.get('ctrl_write_calls') == 0
    if boot.is_file():
        value = read(boot)
        return value.get('worker_dispatched') is False and value.get('new_mj_steps') == 0 and value.get('ctrl_write_calls') == 0
    return False


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase')
    parser.add_argument('--mode',required=True,choices=('plan','run'))
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--timeout',type=float,required=True)
    parser.add_argument('--cpus',default='0,1,2,3')
    parser.add_argument('--pin',type=Path,action='append',default=[])
    sep=sys.argv.index('--')
    args=parser.parse_args(sys.argv[1:sep]); child=sys.argv[sep+1:]
    if not args.phase.replace('_','').isalnum() or not child:
        raise ValueError('Choose a new labeled stage and explicit child')
    out=(ROOT/args.out).resolve()
    if ROOT not in out.parents:
        raise ValueError('Stage output must be inside the SSD version')
    lock=ROOT/'audit'/f'{args.phase}_source_manifest.json'
    launch=ROOT/'audit'/f'{args.phase}_launch_config.json'
    baseline=read(PREVIOUS/'audit/physical_attempt_002_source_manifest.json')
    # Use the canonical read-only dependencies of the previous isolated run.
    pins={k:v for k,v in baseline['canonical_source_sha256'].items() if PREVIOUS not in Path(k).parents}
    files=[Path(__file__),*args.pin]
    files.extend(p for p in WORK.rglob('*') if p.is_file())
    for directory in ('configs','models','evidence','plans','runtime','source_snapshot'):
        files.extend(p for p in (ROOT/directory).rglob('*') if p.is_file())
    if child[0] not in ('-m','-c'):
        files.append(Path(child[0]))
    for p in files:
        p=(ROOT/p).resolve(strict=True)
        value=digest(p)
        if str(p) in pins and pins[str(p)]!=value:
            raise ValueError('Frozen source differs: '+str(p))
        pins[str(p)]=value
    combined = args.phase.startswith('physical')
    if combined:
        if Path(child[0]).resolve() != (ROOT/'source/bootstrap_observation_pilot.py').resolve():
            raise ValueError('Combined launch must use the standard-library bootstrap')
        if out != ROOT/'raw'/args.phase:
            raise ValueError('Combined launch output identity differs from phase')
        green=read(ROOT/'configs/continuation_gate.json')
        if green['status']!='APPEARANCE_STATIC_D0_REFERENCE_PASS':
            raise ValueError('Static D0 in the preselected appearance must pass')
        native=read(ROOT/'plans/native_admission.json')
        if native['status']!='PASS' or native['checked_reference_count']!=860 or native['reference_sha256']!=digest(ROOT/'plans/reference_trajectory.json'):
            raise ValueError('Missing matching native evidence')
    frozen={'phase':args.phase,'output':str(out),'timeout':args.timeout,'cpus':args.cpus,'child':child}
    if args.mode=='plan':
        new(lock,{**baseline,'canonical_source_sha256':pins})
        new(launch,frozen)
    elif read(lock)['canonical_source_sha256']!=pins or read(launch)!=frozen:
        raise ValueError('Launch source/config differs from planned stage')
    if combined and args.mode=='run':
        if out.exists():
            raise FileExistsError('Physical attempt output already exists')
        earlier=sorted((ROOT/'raw').glob('physical*'))
        if any(not zero_launch_proven(p) for p in earlier):
            raise RuntimeError('Earlier attempt may have written or advanced; another run is blocked')
        new(ROOT/'runs'/f'{args.phase}_launch.json',dict(**frozen,policy_manifest_sha256=digest(lock),
            physical_runs_max=1,retry_only_with_zero_writes_and_zero_steps=True))
    argv=[sys.executable,'-B','-m','simulation_validation.isolation',args.mode,
        '--output',str(out),'--source-manifest',str(lock),'--storage-backend','ssd',
        '--cpus',args.cpus,'--timeout-sec',str(args.timeout),'--',*child]
    return subprocess.run(argv,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
