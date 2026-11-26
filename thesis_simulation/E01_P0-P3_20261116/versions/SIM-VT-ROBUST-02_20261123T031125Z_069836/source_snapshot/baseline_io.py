"""Individually check each research input before reading scientific values."""
from pathlib import Path
import csv,hashlib,json,sys
D=Path(__file__).resolve().parents[1]
V=D.parent
R=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
T=V/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
RE=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
F=V/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
C=R/'collision_analysis'
L='SMALL_CORRECTION'
PATH=R/'plans/path_SMALL_CORRECTION'
GR=C/'path_robust_SMALL_CORRECTION'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def rd(p):return json.loads(p.read_bytes())
def save(p,data):
    with p.open('x') as f:json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def writecsv(p,rows):
    with p.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
def verify():
    receipt=D/'audit/parent_readback.csv';idx={v['path']:v['sha256'] for v in csv.DictReader(receipt.open(encoding='utf-8-sig'))}
    manifests={}
    record={}
    def add(p):
        p=Path(p).resolve()
        if str(p) in record:return
        expected=idx.get(str(p))
        if expected is None:
            parent=next(x for x in p.parents if (x/'SHA256SUMS').is_file())
            if parent not in manifests:manifests[parent]=dict((n.lstrip('./'),s) for s,n in (v.split('  ',1) for v in (parent/'SHA256SUMS').read_text().splitlines() if '  ' in v))
            expected=manifests[parent][str(p.relative_to(parent))]
        actual=sha(p);assert actual==expected,str(p)
        record[str(p)]=dict(bytes=p.stat().st_size,sha256=actual)
    for pat in ['error_sets/*','candidate_poses/shortlist.json','models/*','geometry/optical_stress_SMALL_CORRECTION.npz','geometry/optical_stress_original_B.npz','geometry/pose_geometry_inputs.json','geometry/optical_stress_contract.json','geometry/optical_stress_summary.csv','collision_analysis/path_mujoco_witnesses.json','collision_analysis/endpoint_native/native_measured','collision_analysis/endpoint_roster.json','collision_analysis/endpoint_other_links/environment_scope.json','collision_analysis/path_substep_SMALL_CORRECTION/*.npz','collision_analysis/path_substep_SMALL_CORRECTION/final_empirical.json','collision_analysis/path_substep_SMALL_CORRECTION/solved_residual_cells.jsonl.gz','collision_analysis/path_refined_SMALL_CORRECTION/group_membership_recipe.json','collision_analysis/path_refined_SMALL_CORRECTION/every_reference.npz','collision_analysis/path_refined_SMALL_CORRECTION/positive_leaf_certificates.csv.gz','collision_analysis/path_robust_SMALL_CORRECTION/*.npz','collision_analysis/path_robust_SMALL_CORRECTION/summary.json','collision_analysis/path_grid2_SMALL_CORRECTION/nominal*.npz','collision_analysis/path_per_point_SMALL_CORRECTION_final.csv.gz','plans/path_SMALL_CORRECTION/segments.json','plans/path_SMALL_CORRECTION/offline_reference.npz','scripts/endpoint_native.py','scripts/scene.py','scripts/recover.py','scripts/path_platform/**/*']:
        for p in R.glob(pat):
            if p.is_file():add(p)
    for p in rd(R/'geometry/pose_geometry_inputs.json')['sources']:add(p)
    for p in [P/'raw/physics/formal_001/physics_trace.jsonl',T/'tracking/joint_feedback.npz',T/'candidate_trajectories/error_bounds.json',RE/'models/research/observed_state_measured_camera_collision.urdf',RE/'models/research/alicia_original.srdf',P/'models/frozen_scene/model.xml',F/'plans/native_stationary/native/native_configuration.json']:add(p)
    for p in (RE/'models/frozen_scene/assets').iterdir():
        if p.is_file():add(p)
    for p in (P/'models/frozen_scene/assets').iterdir():
        if p.is_file():add(p)
    save(D/'configs/frozen_sources_baseline.json',dict(items=record,input_count=len(record),outer_readback_sha256=sha(receipt),scheme='checked before scientific analysis against parent SHA256SUMS or measured parent source registry'))
def verified():return rd(D/'configs/frozen_sources_baseline.json')
if __name__=='__main__':verify()

