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
        key='--research-fixed-fixture-contract'
        worker[worker.index(key)+1]=str(ROOT/'audit/init/independent_fixture_rebind/configs/fixed_fixture_contract.json')
        worker.extend(('--research-carton-characterization-profile',str(ROOT/'evidence/geometry_envelope.json'),
                       '--research-carton-settling-policy',str(ROOT/'configs/independent_init_settling_policy.json')))
    return worker


def stage_inputs(stage):
    frozen = ROOT/'configs/independent_camera_registration.json'
    pins=[Path(__file__),frozen,ROOT/'evidence/historical_nominal_carton_pose.json',
          *[p for p in (ROOT/'models/frozen_scene').rglob('*') if p.is_file()]]
    if stage=='independent_fixture_rebind':
        bind=ROOT.parent/'SIM-VT-CARTON-BIND-01_20261119T083830Z_b870d6'
        support=ROOT.parent/'SIM-VT-SUPPORT-01_20261119T092033Z_bc82ee'
        fixture_writer=ROOT.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/source/assemble_fixture.py'
        input_root=bind/'models/worker_preflight_03'
        geometry=ROOT/'audit/init/independent_camera_geometry/camera_geometry_receipt.json'
        pins.extend([INIT/'rebind_fixture.py',fixture_writer,geometry,ROOT/'configs/independent_init_scene.json',
            ROOT/'evidence/historical_fixture_contract.json',
            *[p for p in input_root.rglob('*') if p.is_file() and 'pycache' not in p.parts],
            bind/'configs/initial_scene.json',bind/'configs/research_scene.json',
            support/'results/support_geometry.json',support/'plans/original_native_replay/exact_replay.json'])
        return pins,[str(INIT/'rebind_fixture.py'),'--bind',str(bind),'--support',str(support),
                     '--destination',str(ROOT/'audit/init/independent_fixture_rebind'),
                     '--mujoco-runtime',read(ONLINE/'configs/observation_vision.json')['mujoco_path']]
    if stage in ('independent_camera_geometry','independent_camera_settled'):
        child=INIT/('prepare_independent.py' if stage=='independent_camera_geometry' else 'publish_initial.py')
        screen=ROOT.parent/'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526'
        pins+= [child,screen/'supervision/visible_frames.jsonl',
                 screen/'configs/observation_vision.json',ROOT/'configs/appearances/D.json',
                 screen/'source/worktree/simulation_validation/observation_pilot_vision.py']
        dependency = read(ONLINE/'configs/observation_vision.json')['dependencies']['renderer']
        renderer = Path(dependency['path'])
        if sha(renderer)!=dependency['sha256']:
            raise ValueError('INDEPENDENT_RENDERER_IDENTITY_CHANGED')
        pins.append(renderer)
        if stage=='independent_camera_settled':
            pins += [Path(__file__),INIT/'prepare_independent.py',ROOT/'evidence/historical_fixture_contract.json',
                     ROOT/'evidence/geometry_envelope.json']
            pins += [ROOT/'raw/independent_settled'/p for p in ('physically_settled_initial_state.json',
                'settling_result.json','isolation_result.json','trajectory.jsonl')]
            pins += [ROOT/'audit/init/independent_camera_geometry/camera_geometry_receipt.json',
                     ROOT/'configs/independent_init_scene.json',ROOT/'configs/independent_init_settling_policy.json']
        return pins,[str(child)]
    pins += [ROOT/'configs/independent_init_scene.json']
    if stage=='independent_settled':
        policy_path=ROOT/'configs/independent_init_settling_policy.json'
        pins += [policy_path,ROOT/'evidence/geometry_envelope.json',
                 Path(read(policy_path)['fresh_reset_geometry']['path']),
                 Path(read(policy_path)['prior_physical_rejection']['path']),
                 ROOT/'audit/init/fresh_settling_reset_binding.json',
                 ROOT/'audit/init/independent_fixture_rebind/fresh_fixture_authoring_receipt.json',
                 ROOT/'audit/init/independent_fixture_rebind/isolation_result.json']
        fixture=read(policy_path)['fixture']
        fixture_path=Path(fixture['path'])
        fixture_config=read(fixture_path)
        pins.extend([fixture_path,Path(fixture_config['model']['path']),Path(fixture_config['scene']['path'])])
    return pins,original(stage)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('independent_camera_geometry','independent_fixture_rebind','independent_settled','independent_camera_settled'))
    p.add_argument('--cpu',default='0,1')
    p.add_argument('--mode',choices=('plan','run'),required=True)
    args=p.parse_args()
    stage=args.stage
    out=(ROOT/'raw' if stage=='independent_settled' else ROOT/'audit/init')/stage
    source=read(SETTLE/'audit/execution_source_manifest_v2.json')
    pins,child=stage_inputs(stage)
    pins.extend([ROOT/'source_snapshot/native_prepare.py', ROOT/'configs/native_static_initial.json',
        ROOT/'plans/native_selected_linear_bound/continuous_result.json',ROOT/'plans/native_selected_linear_bound/isolation_result.json',
        ROOT/'plans/geometric_selected_pair.json',ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/source_snapshot/native/reappear_geometry.py',
        INIT/'launch_initial.py',INIT/'prepare_independent.py',INIT/'register_initial.py',INIT/'publish_initial.py'])
    
    model_worker='simulation_validation/'
    for name in ('a_physics_worker.py','research_carton_settling.py','research_carton_characterization.py',
                 'research_carton_scene.py','research_fixed_fixture.py','trajectory_component.py','isolation.py'):
        actual=WORKTREE/model_worker/name
        previous=SETTLE/'source/worktree'/model_worker/name
        online=ONLINE/'source/worktree'/model_worker/name
        if sha(actual) != sha(previous):
            if name in ('a_physics_worker.py','isolation.py') and sha(actual)==sha(online):
                continue
            if name=='research_carton_settling.py':
                record=read(ROOT/'audit/init/fresh_settling_reset_binding.json')
                if sha(actual)==record['overlay_sha256'] and sha(previous)==record['original_sha256']:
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
