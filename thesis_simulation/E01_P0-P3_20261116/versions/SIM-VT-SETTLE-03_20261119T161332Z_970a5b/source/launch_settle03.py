"""One reserved physical run plus check-only workers; original kernel isolation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
PARENT = VERSIONS / "SIM-VT-SETTLE-01_20261119T104528Z_adc61f"
ROOT = Path(__file__).resolve().parents[1]
WORKTREE = ROOT / "source/worktree"


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def create(path, obj):
    with path.open('x',encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)
        f.write('\n')


def manifest_init():
    assert ROOT.parent == VERSIONS and ROOT.name.startswith("SIM-VT-SETTLE-03_")
    manifest = read(PARENT / "audit/execution_source_manifest.json")
    canon = manifest["canonical_source_sha256"]
    refs = {}
    for p in WORKTREE.rglob("*"):
        if p.is_file():
            key = str(p.resolve(strict=True))
            v = sha(Path(key))
            if key in canon and v != canon[key]:
                raise ValueError("source identity differs: " + key)
            canon[key] = v
            refs[str(p.relative_to(ROOT))] = v
    for p in (ROOT / "configs/geometry_envelope.json", ROOT / "configs/settling_policy.json", ROOT / "configs/frozen_budget.json", Path(__file__).resolve()):
        canon[str(p)] = sha(p)
        refs[str(p.relative_to(ROOT))] = canon[str(p)]
    fixed = ROOT / "source/worktree/simulation_validation/"
    parent_fixed = PARENT / "source/worktree/simulation_validation/"
    for name in ('a_physics_worker.py','research_carton_scene.py','research_fixed_fixture.py','trajectory_component.py','isolation.py'):
        assert sha(fixed/name)==sha(parent_fixed/name), name
    manifest["new_source_sha256"] = {str(ROOT/k):v for k,v in refs.items() if not (ROOT/k).is_symlink()}
    manifest["archive_parent"] = str(PARENT)
    create(ROOT / "audit/execution_source_manifest_v2.json", manifest)
    create(ROOT / "audit/worker_overlay_inputs_v2.json", refs)


def command(stage, operation):
    budget = read(ROOT/"configs/frozen_budget.json")
    manifest = ROOT / "audit/execution_source_manifest_v2.json"
    role_args = read(PARENT/"settling/preparation/command.json")["command"]
    keys=('--static-scene','--static-zip','--profile','--nominal-camera-registration',
          '--measured-camera-configuration','--initial-scene','--research-carton-scene',
          '--research-fixed-fixture-contract')
    worker=['-m','simulation_validation.a_physics_worker','--audit-only','--headless',
            '--run-id',ROOT.name+'_'+stage,'--opening-m','.05','--rounds','1',
            '--round-sim-sec','4','--max-wall-sec','45','--qualify-stability','--telemetry-rgbd','--record-sensor-stream']
    for key in keys:
        worker.extend((key,role_args[role_args.index(key)+1]))
    worker.extend(('--research-carton-characterization-profile',str(ROOT/'configs/geometry_envelope.json')))
    if stage=='restore':
        snapshot = ROOT/"characterization/physical/physically_settled_initial_state.json"
        result = read(snapshot.parent/"settling_result.json")
        iso = read(snapshot.parent/"isolation_result.json")
        if result.get('status')!='CHARACTERIZATION_PASS' or not result['passed'] or not iso['passed']:
            raise ValueError('COPY_RESTORE_REQUIRES_GENUINE_QUALIFICATION_AND_ISOLATION')
        worker.extend(('--research-carton-settled-initial',str(snapshot)))
    else:
        worker.extend(('--research-carton-settling-policy',str(ROOT/'configs/settling_policy.json')))
    if stage=='preflight_v2':
        worker.append('--research-carton-characterization-check-only')
    if stage=='physical' and operation=='run':
        preflight = ROOT/"characterization/preflight_v2"
        guard = read(preflight/"characterization_preflight.json")
        iso = read(preflight/"isolation_result.json")
        canon = read(manifest)["canonical_source_sha256"]
        if (not iso["passed"] or iso["source_manifest_sha256"]!=sha(manifest) or guard["physics_steps"]!=0
                or guard["profile"]["sha256"]!=canon[str(ROOT/"configs/geometry_envelope.json")]
                or guard["motion_permission"] is not False):
            raise ValueError("ZERO_STEP_PREFLIGHT_NOT_MATCHED")
        create(ROOT/"runs/one_physical_launch.json",dict(
            stage=stage, commanded_physics_step_max=budget["physics_step_max"],
            auto_retry=False, scope="audit-only constant original reference", run_id=ROOT.name+"_"+stage,
            worker_source_manifest_sha256=sha(manifest)))
    argv=[sys.executable,'-B','-m','simulation_validation.isolation',operation,
          '--output',str(ROOT/'characterization'/stage),'--source-manifest',str(manifest),
          '--storage-backend','ssd','--cpus',','.join(map(str,budget['cpu_affinity'])),
          '--timeout-sec',str(budget['isolation_timeout_s']),'--',*worker]
    return subprocess.run(argv,cwd=WORKTREE,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=('init','preflight_v2','physical','restore'))
    parser.add_argument('--plan',action='store_true')
    args=parser.parse_args()
    if args.stage=='init':
        manifest_init()
    else:
        raise SystemExit(command(args.stage, 'plan' if args.plan else 'run'))
