"""Verify all inherited geometry implementation and new-state inputs against original manifests."""
from near_geometry import *
def hm(d):
    return dict((line.split("  ",1)[1],line[:64]) for line in (d/"SHA256SUMS").read_text().splitlines())
prior=hm(PRIOR);root=g.PARENT;native=hm(root)
rows=[]
for ver,names,registry in [(PRIOR,["configs/geometric_match_protocol.json","source_snapshot/geometric_pair.py","source_snapshot/projection_bound.py","source_snapshot/check_proposal_bound.py","audit/init/independent_camera_settled/observed_start.json","raw/independent_settled/trajectory.jsonl","raw/independent_settled/settling_result.json","results/f1391_conditional_bound.json"],prior),(root,["configs/observation_vision.json","evidence/historical_nominal_carton_pose.json","models/frozen_scene/model.xml","source_snapshot/native/reappear_geometry.py"],native)]:
    for name in names:
        truth=registry[name];actual=sha(ver/name);assert truth==actual
        rows.append(dict(source_path=str(ver/name),sha256=actual,verification="archived SHA256SUMS matched",source_manifest_sha256=sha(ver/"SHA256SUMS")))
for p in [ROOT/"audit/init/independent_camera_settled/observed_start.json",sdir/"trajectory.jsonl",sdir/"settling_result.json",ROOT/"configs/design_search.json",ROOT/"configs/B_search_interior.json",ROOT/"configs/strict_window_line_refinement.json"]:
    rows.append(dict(source_path=str(p),sha256=sha(p),verification="new independent source or registered rule; included in current manifest",source_manifest_sha256=None))
write_csv(ROOT/"geometry/geometric_input_verification.csv",rows)
print(len(rows),"geometry input digests archived")
