"""Stage byte-identical historical inputs and the minimum isolated audit overlay."""
import argparse
import json
import hashlib
import os
from pathlib import Path
import shutil

VERSIONS=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
PARENT=VERSIONS/'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
FIXTURE=VERSIONS/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def save(p,a):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(a,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',type=Path,required=True); parser.add_argument('--dest',type=Path,required=True)
    opts=parser.parse_args()
    root=opts.stage.resolve(); dest=opts.dest
    assert dest.parent==VERSIONS and dest.name.startswith('SIM-VT-STATE-BRIDGE-01_')
    anchors={}
    for base in (PARENT,FIXTURE):
        lines=(base/'SHA256SUMS').read_text().splitlines()
        anchors.update({str(base/name):h for h,name in [l.split(maxsplit=1) for l in lines]})
    config={}
    def owned(p,out,known=None):
        if known is None:known=anchors[str(p)]
        assert sha(p)==known, str(p)
        local=root/out
        local.parent.mkdir(parents=True,exist_ok=True)
        with local.open('xb') as target:
            with p.open('rb') as source:shutil.copyfileobj(source,target)
        assert sha(local)==known
        return dict(original_path=str(p),local_path=out,sha256=known)
    scene=PARENT/'characterization/physical/scene'
    model=read(PARENT/'models/frozen_model_identity.json')
    for key, p, out in (
        ('model',scene/'model.xml','models/frozen_scene/model.xml'),
        ('snapshot',PARENT/'characterization/physical/physically_settled_initial_state.json','evidence/parent/settled_snapshot.json'),
        ('restore',PARENT/'characterization/restore/post_settle_revalidation.json','evidence/parent/post_settle_revalidation.json'),
        ('result',PARENT/'characterization/physical/settling_result.json','evidence/parent/settling_result.json'),
        ('trajectory',PARENT/'characterization/physical/trajectory.jsonl','evidence/parent/trajectory.jsonl'),
        ('native_rejection',PARENT/'runs/native_rejection/native_measured_state_rejection.json','evidence/parent/native_rejection.json'),
        ('native_raw',PARENT/'runs/native_rejection/native/queries.jsonl','evidence/parent/native_queries.jsonl'),
        ('fixture',FIXTURE/'configs/fixed_fixture_contract.json','evidence/parent/fixed_fixture_contract.json'),
        ('fixture_scene',FIXTURE/'configs/scene.json','evidence/parent/fixture_scene.json')):
        config[key]=owned(p,out)
    config['assets']=[owned(PARENT/x['path'],'models/frozen_scene/assets/'+Path(x['path']).name,x['sha256']) for x in model['assets']]
    save(root/'configs/restore_inputs.json',config)
    old=PARENT/'source/worktree'
    wd=root/'runtime/worktree'
    for a in ('simulation_validation/__init__.py','simulation_validation/child_bootstrap.py',
              'simulation_validation/isolation.py','simulation_validation/cad_aperture.py','tools/experiment_storage.py',
              '.runtime/integrated_offline_guard.py','.runtime/integrated_import_audit.py'):
        s=old/a
        if s.is_file():
            owned(s,'runtime/worktree/'+a)
    (wd/'.runtime/mujoco-3.2.3').symlink_to((old/'.runtime/mujoco-3.2.3').resolve(strict=True),target_is_directory=True)
    s=read(old/'.runtime/experiment_storage.json')
    s['backends']['ssd'].update(experiment_root=str(dest),archive_root=str(dest/'archive_placeholder'),
        ros_log_root=str(dest/'ros'),maintenance_root=str(dest/'runs'))
    save(wd/'.runtime/experiment_storage.json',s)
    # Reuse the audited canonical source lock, including the exact MuJoCo package.
    data=read(PARENT/'audit/execution_source_manifest_v2.json')
    pinned=data['canonical_source_sha256']
    new={}
    items=[p for p in wd.rglob('*') if p.is_file()]
    items += [root/'source/restore_state_bridge.py',root/'configs/restore_inputs.json']
    items += [root/x['local_path'] for x in config.values() if isinstance(x,dict)]
    items += [root/x['local_path'] for x in config['assets']]
    for p in items:
        name=str(dest/p.relative_to(root)); new[name]=sha(p)
    pinned.update(new)
    data.update(new_source_sha256=new,archive_parent=str(PARENT))
    save(root/'audit/execution_source_manifest.json',data)
    save(root/'configs/restore_budget.json',dict(allowed_physics_steps=0, runtime_isolation_timeout_s=60,
         cpu_affinity=sorted(os.sched_getaffinity(0))[:2], cold_start_call_allowed=False))


if __name__=='__main__':
    main()
