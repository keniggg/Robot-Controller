"""Freeze specific reviewed sources, then use the original isolated launcher."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT/'source/worktree'
APPEARANCE = ROOT.parent/'SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(1048576), b''):
            h.update(data)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def new(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())


def validate_physical(scenario, child, out, timeout, pins):
    route = ROOT/'source/bootstrap_quality_trajectory.py'
    policy = ROOT/f'configs/{scenario}.json'
    protocol = ROOT/'configs/experiment_protocol.json'
    run = read(protocol)['scenarios'][scenario]
    if (run['status']!='ADMITTED' or digest(policy)!=run['policy']['sha256'] or
            child != [str(route),'--policy',str(policy),'--run-id',run['run_id']] or
            out != ROOT/'runs'/scenario or timeout!=run['isolator_wall_limit_s']):
        raise ValueError('Original isolation dispatch differs from frozen run')
    for item in (route, policy, protocol):
        if pins[str(item)] != digest(item):
            raise ValueError('Frozen launcher sources differ: '+str(item))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase')
    parser.add_argument('--mode', required=True, choices=('plan','run'))
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--timeout', type=float, required=True)
    parser.add_argument('--cpus', default='0,1,2')
    parser.add_argument('--pin', type=Path, action='append', default=[])
    sep=sys.argv.index('--')
    args=parser.parse_args(sys.argv[1:sep])
    child=sys.argv[sep+1:]
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{1,80}',args.phase) or not child or not math.isfinite(args.timeout) or args.timeout<=0:
        raise ValueError('Stage requires a safe distinct identifier, explicit child and finite deadline')
    out=(ROOT/args.out).resolve()
    if ROOT not in out.parents:
        raise ValueError('Stage output must be inside the SSD version')
    lock=ROOT/'audit'/f'{args.phase}_source_manifest.json'
    launch=ROOT/'audit'/f'{args.phase}_launch_config.json'
    baseline=read(APPEARANCE/'audit/physical_source_manifest.json')
    pins=dict(baseline['canonical_source_sha256'])
    files=[Path(__file__),*args.pin]
    files.extend(p for p in WORK.rglob('*') if p.is_file() and p.suffix not in ('.pyc','.pyo'))
    for directory in ('configs','models','evidence','plans','source_snapshot'):
        files.extend(p for p in (ROOT/directory).rglob('*') if p.is_file() and p.suffix not in ('.pyc','.pyo'))
    if child[0] not in ('-m','-c'):
        files.append(Path(child[0]))
    for p in sorted(set((ROOT/item).resolve(strict=True) for item in files)):
        sha = digest(p)
        if str(p) in pins and pins[str(p)] != sha:
            raise ValueError('Source differs from the parent lock: '+str(p))
        pins[str(p)] = sha
    physical = re.fullmatch(r'physical_(N[1-3])',args.phase)
    if out.parent==ROOT/'runs' and not physical:
        raise ValueError('Formal trial output requires a preregistered physical stage')
    if physical:
        scenario=physical.group(1)
        validate_physical(scenario,child,out,args.timeout,pins)
    frozen={'phase':args.phase,'output':str(out),'timeout':args.timeout,'cpus':args.cpus,'child':child}
    if args.mode=='plan':
        new(lock,{**baseline,'canonical_source_sha256':pins})
        new(launch,frozen)
    elif read(lock)['canonical_source_sha256']!=pins or read(launch)!=frozen:
        raise ValueError('Launch source differs from the plan')
    if args.mode=='run':
        if out.exists():
            raise FileExistsError(f'Stage already started: {out}')
        if physical:
            # Exclusive durable receipt. An aborted environment cannot reopen the slot.
            new(ROOT/'runs'/f'{scenario}_launch.json',dict(**frozen,manifest_sha256=digest(lock),
                attempt_number=1, allowed_attempts=1))
    argv=[sys.executable,'-B','-m','simulation_validation.isolation',args.mode,
          '--output',str(out),'--source-manifest',str(lock),'--storage-backend','ssd',
          '--cpus',args.cpus,'--timeout-sec',str(args.timeout),'--',*child]
    return subprocess.run(argv,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
