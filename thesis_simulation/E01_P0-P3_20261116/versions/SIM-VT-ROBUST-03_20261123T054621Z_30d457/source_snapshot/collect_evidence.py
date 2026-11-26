"""Copy the sealed evidence subset for offline Windows review, checking prior manifests first."""
import csv
import hashlib
import shutil
from pathlib import Path

root=Path(__file__).resolve().parents[1]
v=root.parent
sets={
'SIM-VT-ROBUST-02_20261123T031125Z_069836':[
 'candidate_paths/B/trajectory.npz','candidate_paths/legs.json','candidate_paths/spatial_legs.json',
 'configs/frozen_sources_fixed_AB.json','configs/cert_roster_continuous_B.json',
 'configs/final_selection.json','error_sets/sets.npz','continuous_certificates/final_path_binding.json',
 'continuous_certificates/scientific_readback.json','continuous_certificates/all_methods_summary.json',
 'continuous_certificates/common_check.json','continuous_certificates/common_tighter/independent_verification.json',
 'continuous_certificates/common_tighter/stage_summary.csv','continuous_certificates/common_tighter/isolated/strengthened_common.npz',
 'continuous_certificates/final_leaf_times/*B*','collision_analysis/precision_frontier_B.json',
 'collision_analysis/station_profile_final.csv','results/design_segment_indices.csv','results/design_observation_samples.csv',
 'results/observation_waypoint_cover.json','results/decision.json'],
'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228':[
 'raw/independent_settled/physically_settled_initial_state.json','raw/independent_settled/trajectory.jsonl',
 'audit/init/independent_camera_settled/observed_start.json','raw/physics/formal_001/restore_verification.json',
 'raw/independent_settled/fixed_fixture_binding.json','audit/init/independent_fixture_rebind/configs/fixed_fixture_contract.json',
 'audit/init/independent_fixture_rebind/configs/scene.json','source_snapshot/obspose_worker.py'],
'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877':[
 'models/frozen_scene/model.xml','models/frozen_scene/assets/*','models/frozen_scene/source_rgb_texture.png',
 'models/research/observed_state_measured_camera_collision.urdf','models/research/alicia_original.srdf',
 'configs/observation_vision.json'],
'SIM-VT-ROBUST-01_20261122T120214Z_b6197c':[
 'models/frozen_model_sources.csv','models/acm_pairs.csv','models/scene_semantics.json']}
rows=[]
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
out=root/'source_snapshot'/'sealed_inputs'
for version,patterns in sets.items():
    base=v/version
    checkfile=base/'SHA256SUMS'
    manifest={s.split('  ',1)[1].lstrip('./'):s.split('  ',1)[0] for s in checkfile.read_text().splitlines() if '  ' in s}
    for pattern in patterns:
        selected=sorted(p for p in base.glob(pattern) if p.is_file())
        if not selected: raise ValueError(pattern)
        for p in selected:
            name=p.relative_to(base)
            want=manifest[str(name)]
            if sha(p)!=want: raise ValueError(str(p))
            rows.append(dict(version=version,relative_path=str(name),bytes=p.stat().st_size,sha256=want,
                          parent_manifest_sha256=sha(checkfile),parent_path=str(p)))
# Nothing is copied until every selected input has matched.
for row in rows:
    dest=out/row['version']/row['relative_path']
    dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists(): raise FileExistsError(dest)
    shutil.copyfile(row['parent_path'],dest)
    assert sha(dest)==row['sha256']
with (root/'audit'/'source_subset_readback.csv').open('x',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader();w.writerows(rows)
print('Verified sealed evidence subset:',len(rows),'files')
