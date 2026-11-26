"""Build an independent SSD staging tree from verified handoff material."""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import struct
import sys

BASE=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
PARENT=BASE/'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'
STAGE=Path('/tmp/obspilot01/stage')
DEST=BASE/Path('/tmp/obspilot01/version').read_text().strip()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path,data):
    with (STAGE/path).open('x',encoding='utf-8') as out:
        out.write(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')


def build():
    for part in ('audit','configs','models','plans','raw','source','supervision','results','figures','screenshots','reports','evidence','runs','runtime'):
        (STAGE/part).mkdir()
    pins={Path(row.split(maxsplit=1)[1]):row.split(maxsplit=1)[0]
          for row in (PARENT/'SHA256SUMS').read_text().splitlines()}
    ledger={}
    def copy(source,dest):
        src=PARENT/source;dst=STAGE/dest
        assert not src.is_symlink() and digest(src)==pins[Path(source)],str(src)
        dst.parent.mkdir(parents=True,exist_ok=True)
        with src.open('rb') as inp,dst.open('xb') as out:
            shutil.copyfileobj(inp,out)
        assert digest(dst)==pins[Path(source)]
        ledger[str(dest)]=dict(origin=str(src),sha256=pins[Path(source)])

    for item in (PARENT/'models').rglob('*'):
        if item.is_file(): copy(item.relative_to(PARENT),item.relative_to(PARENT))
    keep={
      'raw/hold/end_snapshot.json':'evidence/observed_start.json',
      'raw/hold/hold_result.json':'evidence/control_handoff_result.json',
      'raw/hold/state_reference_reconciliation.csv':'evidence/hold_start_reference_mapping.csv',
      'results/acceptance.json':'evidence/control_handoff_acceptance.json',
      'configs/control_handoff_policy.json':'evidence/control_handoff_policy.json',
      'screenshots/manifest.json':'evidence/control_handoff_screenshots_manifest.json',
      'source/render_hold_snapshots_v3.py':'source/render_hold_snapshots_v3.py',
      'source/make_windows_handoff.py':'source/make_windows_handoff.py',
      'reports/SIM-VT-CONTROL-HANDOFF-01_总报告.md':'evidence/control_handoff_report.md',
    }
    for name in ('historical_fixture_contract.json','historical_nominal_carton_pose.json','geometry_envelope.json','settling_policy.json','frozen_observed_scene.json','align_fk_baseline.json',
                 'compiled_collision_receipt.json','align_fcl_prior_verdict.json','settle03_trajectory.jsonl','settle03_restore_independent_link.json'):
        keep['evidence/'+name] = 'evidence/'+name
    for src,dst in keep.items():copy(src,dst)
    shutil.copytree(PARENT/'source/worktree',STAGE/'source/worktree',symlinks=True,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    storage=STAGE/'source/worktree/.runtime/experiment_storage.json'
    assert not storage.is_symlink()
    cfg=json.loads(storage.read_bytes())
    cfg['backends']['ssd'].update(experiment_root=str(DEST),archive_root=str(DEST/'archive_placeholder'),
        ros_log_root=str(DEST/'ros'),maintenance_root=str(DEST/'raw'))
    storage.write_text(json.dumps(cfg,indent=2,ensure_ascii=False)+'\n')
    save(Path('audit/locked_inputs.json'), ledger)
    st=json.loads((STAGE/'evidence/observed_start.json').read_bytes())
    assert st['source_step']==228 and st['simulation_time_s']==0.45600000000000035
    assert len(st['state'])==146 and st['ctrl'][-2:]==[-.025,.025]
    mapping=list(csv.DictReader((STAGE/'evidence/hold_start_reference_mapping.csv').open()))
    audit=[]
    for row in mapping:
        q=st['qpos'][int(row['qpos_address'])]
        v=st['qvel'][int(row['qvel_address'])]
        c=st['ctrl'][int(row['actuator_id'])]
        assert float(row['mechanical_min'])<=q<=float(row['mechanical_max'])
        assert float(row['command_min'])<=c<=float(row['command_max'])
        audit.append(dict(joint=row['joint'],unit=row['unit'],
            position=q,speed=v,applied_reference=c,error=q-c,
            qpos_address=int(row['qpos_address']),qvel_address=int(row['qvel_address']),actuator_id=int(row['actuator_id']),
            mechanical_limits=[float(row['mechanical_min']),float(row['mechanical_max'])],
            command_limits=[float(row['command_min']),float(row['command_max'])]))
    save(Path('configs/last_applied_reference.json'),dict(source_step=st['source_step'],simulation_time_s=st['simulation_time_s'],
         source_group_id=st['source_group_id'],control_reference=st['ctrl'],source_snapshot_sha256=digest(STAGE/'evidence/observed_start.json'),
         control_reference_f64le_sha256=hashlib.sha256(struct.pack('<8d',*st['ctrl'])).hexdigest(),observed_channels=audit))
    with (STAGE/'results/observed_start_reference.csv').open('x',encoding='utf-8',newline='') as hand:
         rows=[]
         for row in audit:
             m=row.pop('mechanical_limits');c=row.pop('command_limits')
             rows.append(dict(**row,mechanical_min=m[0],mechanical_max=m[1],command_min=c[0],command_max=c[1]))
         writer=csv.DictWriter(hand,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


if __name__=='__main__':
    build()
