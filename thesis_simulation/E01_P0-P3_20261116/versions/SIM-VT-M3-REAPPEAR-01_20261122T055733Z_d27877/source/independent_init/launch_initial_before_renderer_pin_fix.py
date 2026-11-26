"""Original kernel isolation for geometry, cold-state readback, and fixed settling."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
WORKTREE = ROOT/'source/independent_init_worktree'
SETTLE = ROOT.parent/'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
ONLINE = ROOT.parent/'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'
INIT = ROOT/'source/independent_init'


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1048576),b''):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def save(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def reference(path):
    return dict(path=str(path.resolve(strict=True)),sha256=sha(path))


def original(stage):
    archive = read(SETTLE/'characterization/physical/command.json')['command']
    keys = ('--static-scene','--static-zip','--profile','--nominal-camera-registration',
            '--measured-camera-configuration','--research-carton-scene','--research-fixed-fixture-contract')
    worker=['-m','simulation_validation.a_physics_worker','--audit-only','--headless',
            '--run-id',ROOT.name+'_'+stage,'--opening-m','.05','--rounds','1',
            '--round-sim-sec','4','--max-wall-sec','45','--qualify-stability',
            '--telemetry-rgbd','--record-sensor-stream']
    for key in keys:
        worker.extend((key,archive[archive.index(key)+1]))
    worker.extend(('--initial-scene',str(ROOT/'configs/independent_init_scene.json')))
    if stage=='independent_settled':
        worker.extend(('--research-carton-characterization-profile',str(ROOT/'evidence/geometry_envelope.json'),
                       '--research-carton-settling-policy',str(ROOT/'configs/independent_init_settling_policy.json')))
    return worker


def stage_inputs(stage):
    frozen = ROOT/'configs/independent_camera_registration.json'
    pins=[Path(__file__),frozen,ROOT/'evidence/historical_nominal_carton_pose.json',
          *[p for p in (ROOT/'models/frozen_scene').rglob('*') if p.is_file()]]
    if stage in ('independent_camera_geometry','independent_camera_settled'):
        child=INIT/('prepare_independent.py' if stage=='independent_camera_geometry' else 'publish_initial.py')
        pins+= [child,ONLINE/'supervision/visible_frames.jsonl',
                 ONLINE/'configs/observation_vision.json',ROOT/'configs/appearances/D.json',
                 ONLINE/'source/worktree/simulation_validation/observation_pilot_vision.py']
        if stage=='independent_camera_settled':
            pins += [ROOT/'raw/independent_settled'/p for p in ('physically_settled_initial_state.json',
                'settling_result.json','isolation_result.json','trajectory.jsonl')]
            pins += [ROOT/'audit/init/independent_camera_geometry/camera_geometry_receipt.json',
                     ROOT/'configs/independent_init_scene.json',ROOT/'configs/independent_init_settling_policy.json']
        return pins,[str(child)]
    pins += [ROOT/'configs/independent_init_scene.json']
    if stage=='independent_settled':
        policy_path=ROOT/'configs/independent_init_settling_policy.json'
        pins += [policy_path,ROOT/'evidence/geometry_envelope.json',
                 Path(read(policy_path)['prior_physical_rejection']['path'])]
    return pins,original(stage)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('independent_camera_geometry','independent_cold_reset','independent_settled','independent_camera_settled'))
    p.add_argument('--cpu',default='0,1')
    p.add_argument('--mode',choices=('plan','run'),required=True)
    args=p.parse_args()
    stage=args.stage
    out=(ROOT/'raw' if stage=='independent_settled' else ROOT/'audit/init')/stage
    source=read(SETTLE/'audit/execution_source_manifest_v2.json')
    pins,child=stage_inputs(stage)
    model_worker='simulation_validation/'
    for name in ('a_physics_worker.py','research_carton_settling.py','research_carton_characterization.py',
                 'research_carton_scene.py','research_fixed_fixture.py','trajectory_component.py','isolation.py'):
        actual=WORKTREE/model_worker/name
        previous=SETTLE/'source/worktree'/model_worker/name
        online=ONLINE/'source/worktree'/model_worker/name
        if sha(actual) != sha(previous):
            if name in ('a_physics_worker.py','isolation.py') and sha(actual)==sha(online):
                continue
            raise ValueError('SETTLING_GUARD_MISMATCH:'+name)
    pins.extend(p for p in WORKTREE.rglob('*') if p.is_file() and not p.suffix in ('.pyc','.pyo'))
    for file in pins:
        r=reference(file)
        earlier=source['canonical_source_sha256'].setdefault(r['path'],r['sha256'])
        if earlier != r['sha256']:
            raise ValueError('SOURCE_PIN_MISMATCH:'+r['path'])
    local=ROOT/'audit/init'/f'{stage}_sources.json'
    if args.mode=='plan':
        save(local,source)
    elif read(local)!=source:
        raise ValueError('STAGE_SOURCE_CHANGED')
    command=[sys.executable,'-B','-m','simulation_validation.isolation',args.mode,
        '--output',str(out),'--source-manifest',str(local),'--storage-backend','ssd',
        '--cpus',args.cpu,'--timeout-sec','120','--',*child]
    return subprocess.run(command,cwd=WORKTREE,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    raise SystemExit(main())
