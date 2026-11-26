"""Stage only the sources read by the constrained ANCHOR-01 analysis."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

BASE=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
PILOT=BASE/'SIM-VT-OBS-PILOT-02_20261120T104108Z_44b290'


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def write(path,value):
    with path.open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def stage(stage,destination):
    if destination.parent!=BASE or not destination.name.startswith('SIM-VT-ANCHOR-01_'):
        raise ValueError('Unexpected independent destination')
    for name in ('audit','configs','evidence','figures','models','plans','raw','reports','results','runs','runtime','source'):
        (stage/name).mkdir()
    expected={name:h for h,name in (line.split(maxsplit=1) for line in
        (PILOT/'SHA256SUMS').read_text().splitlines())}
    ledger={}
    def keep(source,dest=None):
        original=PILOT/source
        target=stage/(dest or source)
        h=digest(original)
        if h!=expected[str(source)] or original.is_symlink():
            raise ValueError('Locked input differs '+str(source))
        target.parent.mkdir(parents=True,exist_ok=True)
        with original.open('rb') as f,target.open('xb') as g:
            shutil.copyfileobj(f,g)
        if digest(target)!=h:
            raise ValueError('Copied input differs '+str(target))
        ledger[target.relative_to(stage).as_posix()]={'path':str(original),'sha256':h}

    for p in (PILOT/'models').rglob('*'):
        if p.is_file():
            keep(p.relative_to(PILOT))
    for name in ('observation_vision.json','last_applied_reference.json'):
        keep('configs/'+name)
    for name in ('observed_start.json','historical_fixture_contract.json','historical_nominal_carton_pose.json',
        'settle03_restore_independent_link.json','geometry_envelope.json','settling_policy.json',
        'frozen_observed_scene.json','control_handoff_result.json','control_handoff_acceptance.json'):
        keep('evidence/'+name)
    for name in ('acceptance.json','offline_reconciliation.json'):
        keep('results/'+name,'evidence/pilot02/'+name)
    keep('configs/observation_pilot_policy.json','evidence/pilot02/observation_pilot_policy.json')
    keep('reports/SIM-VT-OBS-PILOT-02_总报告.md','evidence/pilot02/pilot02_report.md')
    for name in ('observation_result.json','vision/frames.jsonl','vision/detections.jsonl','vision/tracking_q1.jsonl','vision/vision_summary.json'):
        keep('raw/physical_attempt_002/'+name,'evidence/pilot02/'+Path(name).name)
    for name in ('bootstrap_observation_pilot.py','audit_observation_vision_pilot02.py','make_windows_handoff.py'):
        keep('source/'+name)
    shutil.copytree(PILOT/'source/worktree', stage/'source/worktree', symlinks=True,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    for module in ('a_physics_worker.py','research_observation_pilot.py','observation_pilot_vision.py'):
        loc='source/worktree/simulation_validation/'+module
        if digest(stage/loc)!=expected[loc]:
            raise ValueError('Worker copy differs from archived module '+module)
    conf=stage/'source/worktree/.runtime/experiment_storage.json'
    if conf.is_symlink():
        raise ValueError('Read-only ancestor config')
    cfg=json.loads(conf.read_bytes())
    cfg['backends']['ssd'].update(experiment_root=str(destination),archive_root=str(destination/'archive_placeholder'),
        ros_log_root=str(destination/'ros'),maintenance_root=str(destination/'raw'))
    conf.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
    vis=json.loads((stage/'configs/observation_vision.json').read_bytes())
    for name,pin in vis['dependencies'].items():
        if digest(Path(pin['path']))!=pin['sha256']:
            raise ValueError('Frozen vision dependency differs '+name)
    start=json.loads((stage/'evidence/observed_start.json').read_bytes())
    r=json.loads((stage/'evidence/pilot02/observation_result.json').read_bytes())
    assert start['source_step']==228 and start['simulation_time_s']==0.45600000000000035
    assert len(start['state'])==146 and r['physical_component_completed'] and r['new_mj_steps']==859
    write(stage/'audit/pilot02_source_lineage.json',ledger)
    write(stage/'audit/prior_verified_scope.json',dict(status='READBACK_PASS',source_step=start['source_step'],
        source_time_s=start['simulation_time_s'],source_snapshot_sha256=ledger['evidence/observed_start.json']['sha256'],
        prior_physical_steps=r['new_mj_steps'], prior_online_frames=r['complete_visual_capture_calls'],
        copied_source_files=len(ledger),vision_dependencies_same_bytes=len(vis['dependencies']),
        current_new_physical_steps=0,prior_native_admission_reused_for_new_path=False))


if __name__=='__main__':
    stage(*(Path(x) for x in sys.argv[1:]))
