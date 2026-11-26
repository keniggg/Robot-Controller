"""Fresh CONTACT native planning under the original isolation toolkit."""
import argparse
import hashlib
import json
from pathlib import Path
import os
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT.parent/'SIM-VT-APPEARANCE-01_20261121T030414Z_133f92'
CONTACT=ROOT.parent/'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'
WORK=ROOT/'source/native_worktree'
NATIVE=ROOT.parent/'SIM-VT-ANCHOR-01_20261120T113823Z_7aced4/runtime/bin/native_anchor'
CONF=ROOT.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'


def digest(p):
    with p.open('rb') as f:
        h=hashlib.sha256()
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
        return h.hexdigest()


def obj(p):
    return json.loads(p.read_bytes())


def new(p,x):
    with p.open('x',encoding='utf-8') as f:
        json.dump(x,f,ensure_ascii=False,indent=2)
        f.write('\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('plan','run'),required=True)
    p.add_argument('--cpu',type=int,default=6)
    x=p.parse_args()
    assert x.cpu in os.sched_getaffinity(0)
    ancestor=obj(BASE/'audit/physical_source_manifest.json')
    pins=dict(ancestor['canonical_source_sha256'])
    history=obj(CONTACT/'audit/contact_native_source_manifest.json')['canonical_source_sha256']
    files=[Path(__file__),NATIVE,CONF]
    for directory in (WORK,ROOT/'models',ROOT/'evidence',ROOT/'source_snapshot/native',ROOT/'configs/approach'):
        files.extend(p for p in directory.rglob('*') if p.is_file() and p.suffix not in ('.pyo','.pyc'))
    for name in sorted({p.resolve(strict=True) for p in files}):
        value=digest(name)
        if str(name) in pins:
            assert pins[str(name)]==value
        if name in (NATIVE,CONF):
            assert history[str(name)]==value, name
        pins[str(name)]=value
    policy=ROOT/'configs/approach/candidate_protocol.json'
    roster=ROOT/'audit/m3_native_source_manifest.json'
    command=ROOT/'audit/m3_native_launch.json'
    out=ROOT/'plans/approach'
    entry=ROOT/'source_snapshot/native/plan_contact_approach.py'
    config=dict(output=str(out),cpu=x.cpu,wall_limit_s=430,entry=str(entry),policy=str(policy),native=str(NATIVE),
                native_config=str(CONF),guards='original zero-step Native planner / scenario and 2ms all-reference FCL',
                zero_motion=True)
    if x.mode=='plan':
        new(roster,{**ancestor,'canonical_source_sha256':pins})
        new(command,config)
    else:
        assert obj(roster)['canonical_source_sha256']==pins and obj(command)==config and not out.exists()
    argv=[sys.executable,'-B','-m','simulation_validation.isolation',x.mode,'--output',str(out),
          '--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(x.cpu),'--timeout-sec','430',
          '--',str(entry),'--root',str(ROOT),'--native',str(NATIVE),'--config',str(CONF),'--design',str(policy)]
    return subprocess.run(argv,cwd=WORK,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
