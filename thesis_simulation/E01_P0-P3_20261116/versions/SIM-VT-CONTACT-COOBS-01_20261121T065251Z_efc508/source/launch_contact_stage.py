"""Launch one guarded contact acquisition or one no-motion review stage."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'source/worktree'
BASE=ROOT.parent/'SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda:f.read(1048576),b''):
            digest.update(data)
    return digest.hexdigest()


def write(path,data):
    with path.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())


def zero_qualified_attempt(output):
    recorder=output/'isolation_result.json'
    if not recorder.is_file():
        return False
    iso=read(recorder)
    if not iso['sandbox']['private_namespace_verified'] or any(
            iso[key] for key in ('source_changed','import_violations','boundary_attempts')):
        return False
    for name in ('observation_result.json','worker_exception.json','bootstrap_or_worker_exception.json'):
        file=output/name
        if not file.is_file():
            continue
        status=read(file)
        steps=status.get('real_mj_step_calls',status.get('new_mj_steps'))
        writes=status.get('ctrl_write_calls')
        if name.startswith('bootstrap') and status.get('worker_dispatched') is not False:
            continue
        return steps==writes==0
    return False


def validate_physical(args,child,out):
    protocol=read(ROOT/'configs/protocol.json')
    policy=ROOT/'configs/contact_policy.json'
    boot=ROOT/'source/bootstrap_contact_coobs.py'
    if (protocol['status']!='CONTACT_PROTOCOL_FROZEN' or sha(policy)!=protocol['policy_sha256'] or
        child!=[str(boot),'--policy',str(policy),'--run-id',protocol['run_id']] or
        out!=ROOT/'raw'/args.phase or args.timeout!=protocol['isolator_wall_limit_s']):
        raise ValueError('Dispatch differs from frozen scene/worker contract')
    for key in ('native_admission','closure_admission','native_isolation','region_validation'):
        item=protocol['sources'][key]
        file=ROOT/item['path']
        if sha(file)!=item['sha256']:
            raise ValueError('Required contact authorization changed: '+key)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('phase')
    ap.add_argument('--mode',required=True,choices=('plan','run'))
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--timeout',type=float,required=True)
    ap.add_argument('--cpus',default='0,1,2,3')
    ap.add_argument('--pin',type=Path,action='append',default=[])
    idx=sys.argv.index('--')
    args=ap.parse_args(sys.argv[1:idx])
    child=sys.argv[idx+1:]
    if not re.fullmatch('[A-Za-z][A-Za-z0-9_]{1,72}',args.phase) or not child or not math.isfinite(args.timeout) or args.timeout<=0:
        raise ValueError('Invalid scoped stage')
    out=(ROOT/args.out).resolve()
    if ROOT not in out.parents:
        raise ValueError('Output outside isolated SSD study')
    physical=re.fullmatch('contact_attempt_[0-9]{3}',args.phase)
    if out.parent==ROOT/'raw' and not physical:
        raise ValueError('Physical output must identify a single authorized attempt')
    if physical:
        validate_physical(args,child,out)
    source=read(BASE/'audit/physical_source_manifest.json')
    pins=dict(source['canonical_source_sha256'])
    files=[Path(__file__),*args.pin]
    for parent in (WORK,ROOT/'configs',ROOT/'evidence',ROOT/'plans',ROOT/'models',ROOT/'source_snapshot'):
        files.extend(p for p in parent.rglob('*') if p.is_file() and p.suffix not in ('.pyo','.pyc'))
    if child[0] not in ('-m','-c'):
        files.append(Path(child[0]))
    if physical:
        sensor=read(ROOT/'configs/tactile_contact_protocol.json')
        for leaf,digest in sensor['canonical_source_sha256'].items():
            if sha(Path(leaf))!=digest or leaf in pins and pins[leaf]!=digest:
                raise ValueError('Frozen tactile source changed: '+leaf)
            pins[leaf]=digest
    for file in sorted({(ROOT/x).resolve(strict=True) for x in files}):
        digest=sha(file)
        if str(file) in pins and pins[str(file)]!=digest:
            raise ValueError('Sealed parent source changed: '+str(file))
        pins[str(file)]=digest
    lock=ROOT/'audit'/f'{args.phase}_source_manifest.json'
    run_cfg=ROOT/'audit'/f'{args.phase}_launch_config.json'
    frozen=dict(phase=args.phase,out=str(out),timeout=args.timeout,cpus=args.cpus,child=child)
    if args.mode=='plan':
        write(lock,{**source,'canonical_source_sha256':pins})
        write(run_cfg,frozen)
    elif read(lock)['canonical_source_sha256']!=pins or read(run_cfg)!=frozen:
        raise ValueError('Original isolation request changed since plan')
    if args.mode=='run':
        if out.exists():
            raise FileExistsError(str(out))
        if physical:
            previous=sorted((ROOT/'raw').glob('contact_attempt_*_launch.json'))
            for receipt in previous:
                earlier=Path(read(receipt)['out'])
                if not zero_qualified_attempt(earlier):
                    raise RuntimeError('Earlier execution does not prove zero writes and zero steps')
            write(ROOT/'raw'/f'{args.phase}_launch.json',dict(**frozen,source_manifest_sha256=sha(lock),
                        allowed_integrating_trials=1,retry_requires_sealed_zero_calls=True))
    command=[sys.executable,'-B','-m','simulation_validation.isolation',args.mode,
            '--output',str(out),'--source-manifest',str(lock),'--storage-backend','ssd',
            '--cpus',args.cpus,'--timeout-sec',str(args.timeout),'--',*child]
    return subprocess.run(command,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
