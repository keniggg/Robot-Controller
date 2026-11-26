"""Verify sealed sources and original platform entry point identities, without loading them."""
import csv, hashlib, json
from pathlib import Path
D=Path(__file__).resolve().parents[1]
P=D.parent
R='SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
H='SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910'
D0={'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526':[], 'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9':[],
    'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561':[],H:['frame_manifest.csv','detector_stage_audit.csv','detection_score_vs_visibility.csv','results/diagnostic_readback.json','latency_audit.csv'],
    R:['source_snapshot/native/reappear_geometry.py','models/frozen_scene/model.xml','raw/contact_attempt_001/vision/frames.jsonl','supervision/visible_frames.jsonl',
       'raw/contact_attempt_001/trajectory.jsonl','configs/independent_init_scene.json','configs/observation_vision.json','configs/appearances/D.json',
       'source/indep_native_prepare.py','source/evaluate_contact_visibility.py']}
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
    return h.hexdigest()
def main():
    rows=[]
    for name, paths in D0.items():
        root=P/name
        listing=root/'SHA256SUMS'
        expected={}
        for line in listing.read_text(encoding='utf-8-sig').splitlines():
            key,label=line.split(None,1);expected[label.lstrip('*').strip()]=key
        for rel in ['experiment_manifest.json',*paths]:
            path=root/rel
            digest=sha(path)
            assert expected[rel]==digest,(rel,path,digest)
            rows.append([str(path),str(path.resolve()),path.stat().st_size,digest,sha(listing),'matches parent SHA256SUMS'])
    for name in ['a_physics_run.py','a_physics_worker.py','native_moveit.py','virtual_execution.py','research_observation_pilot.py']:
        path=P/R/'source/worktree/simulation_validation'/name
        assert path.exists()
        rows.append([str(path),str(path.resolve()),path.stat().st_size,sha(path),'','current read-only platform chain, links resolved'])
    out=D/'audit/source_lineage.csv'
    with out.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f);writer.writerow(['source_path','resolved_file','bytes','sha256','sealed_parent_index_sha256','basis']);writer.writerows(rows)
if __name__=='__main__':main()
