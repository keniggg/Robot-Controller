from pathlib import Path
import hashlib, json, csv
import numpy as np
from PIL import Image
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
C=D.parent/'SIM-VT-CONTACT-VISION-01_20261122T070848Z_348bd2'
R=P/'raw/contact_attempt_001'
V=R/'vision'
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
    return h.hexdigest()
def save(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def csvout(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def rows(path):
    with path.open() as f:
        yield from map(json.loads,f)
def main():
    fixed=json.loads((D/'configs/fixed_exposures.json').read_text())
    ids=fixed['positive_reference_ids']+fixed['negative_reference_ids']
    assert len(ids)==len(set(ids))==24
    parents=[P,C,D.parent/'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9',D.parent/'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526',D.parent/'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561']
    indexes={p:{name:dig for dig,name in (x.split('  ',1) for x in (p/'SHA256SUMS').read_text().splitlines())} for p in parents}
    ledger=[]
    def check(f,p=None,expected=None):
        if p is not None: expected=indexes[p][f.relative_to(p).as_posix()]
        actual=sha(f)
        assert expected is None or expected==actual,str(f)
        ledger.append(dict(path=str(f),sha256=actual,bytes=f.stat().st_size,check='pinned archive or config' if expected else 'manifest fingerprint'))
        return actual
    for p in parents:
        check(p/'SHA256SUMS')
    for n in ['frames.jsonl','detections.jsonl','tracking_q1.jsonl','result_delivery.jsonl','depth_support.npy']:
        check(V/n,P)
    for f in [P/'configs/observation_vision.json',P/'configs/m3_online_dependencies.json',R/'tactile/abstract_deliveries.jsonl',R/'vision_preflight/frames.jsonl']:
        check(f,P)
    for n in ['audit/baseline_exposure_sources.csv','raw_replay/B/extra_detection.json','source_snapshot/replay_branch.py','raw_replay/B/receipt.json']:
        check(C/n,C)
    cfg=json.loads((P/'configs/observation_vision.json').read_text())
    for dep in cfg['dependencies'].values():
        check(Path(dep['path']),expected=dep['sha256'])
    for dep in json.loads((P/'configs/m3_online_dependencies.json').read_text())['dependencies'].values():
        if 'path' in dep: check(P/dep['path'],P)
        rel=Path(dep['source_relpath'])
        origin=D.parent if rel.parts[0]==dep['source_version'] else D.parent/dep['source_version']
        check(origin/rel,expected=dep['sha256'])
    for p in parents[2:4]:
        check(p/'configs/observation_vision.json',p)
    with (C/'audit/baseline_exposure_sources.csv').open(encoding='utf-8-sig') as f:
        other={int(row['frame_id']):row for row in csv.DictReader(f)}
    selected=[]
    for f in rows(V/'frames.jsonl'):
        i=f['frame_id']
        if i not in ids:continue
        rgb,depth=V/f['rgb_path'],V/f['depth_path']
        assert check(rgb,P)==f['rgb_sha256']==other[i]['rgb_sha256']
        assert check(depth,P)==f['depth_sha256']==other[i]['depth_sha256']
        with Image.open(rgb) as im:
            im.load(); assert im.size==(653,489) and im.mode=='RGB'
        z=np.load(depth,allow_pickle=False);assert z.shape==(489,653)
        selected.append(dict(frame_id=i,source_step=f['source_step'],source_time_s=f['source_time_s'],rgb_path=str(rgb),rgb_sha256=f['rgb_sha256'],depth_path=str(depth),depth_sha256=f['depth_sha256'],finite_positive_depth_pixels=int((np.isfinite(z)&(z>0)).sum()),frame_uid=f['frame_uid']))
    assert [r['frame_id'] for r in selected]==ids
    csvout(D/'audit/input_frames.csv',selected)
    csvout(D/'audit/inputs.csv',ledger)
    save(D/'audit/input_gate.json',dict(status='PASS',exposures=len(selected),files_checked=len(ledger),protocol=sha(D/'configs/fixed_exposures.json'),ledger=sha(D/'audit/inputs.csv'),weights=cfg['dependencies']['weights'],frozen=cfg['detector_provenance']))
    print('INPUT_PASS',len(selected),len(ledger))
if __name__=='__main__': main()
