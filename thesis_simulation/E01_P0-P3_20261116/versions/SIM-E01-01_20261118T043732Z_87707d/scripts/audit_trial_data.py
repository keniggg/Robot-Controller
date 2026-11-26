"""Read back physics, masks and two independent resets from saved SIM-E01 trials."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from scope import read, save, sha, verify
from package_media import DATA, RESULT, PHASES, frame_phase, jsonl, path_for


IDENTITY_FIELDS=("frame_id","timestamp_sim","simulation_phase","regular_sample")
PIXEL_FIELDS=("rgb_path","depth_path","gt_projected_mask","gt_visible_mask","scene_path")


def trial(root,name):
    src=root/DATA/"annotations"/name
    frames=jsonl(src/"frames.jsonl")
    physics=root/DATA/"physics_truth"/name
    dense=jsonl(physics/"steps.jsonl")
    summary=read(physics/"summary.json")
    ids=[int(row["frame_id"]) for row in frames]
    assert len(ids)==len(set(ids)) and ids==sorted(ids)
    assert all(float(a["timestamp_sim"])<=float(b["timestamp_sim"]) for a,b in zip(frames,frames[1:]))
    assert 0<len(dense) and len(frames)<=len(dense)
    compared=Counter()
    occlusion_sources=Counter()
    for row in frames:
        projected=np.load(path_for(root,row["gt_projected_mask"]),allow_pickle=False)
        visible=np.load(path_for(root,row["gt_visible_mask"]),allow_pickle=False)
        depth=np.load(path_for(root,row["depth_path"]),allow_pickle=False)
        assert projected.shape==visible.shape==depth.shape==(489,653)
        assert projected.dtype==visible.dtype==np.bool_ and depth.dtype==np.float32
        p,v=int(projected.sum()),int(visible.sum())
        assert not np.any(visible & ~projected)
        assert p==row["projected_area_px"] and v==row["visible_area_px"]
        if p:
            assert abs(row["visibility_ratio"]-v/p)<1e-12
            assert abs(row["occlusion_ratio"]-(1-v/p))<1e-12
        else:
            assert row["visibility_ratio"] is None and row["occlusion_ratio"] is None
        assert sum((row.get("occlusion_sources") or {}).values())==p-v
        occlusion_sources.update(row.get("occlusion_sources") or {})
        compared["projected_positive"]+=int(p>0)
        compared["partial_geometric"]+=int(0<v<p)
        compared["full_geometric"]+=int(v==0<p)
        compared["no_native_projection"]+=int(p==0)
        compared["known_FOV_coverage"]+=int(row.get("fov_coverage_ratio") is not None)
        compared["FOV_truncated"]+=int(row.get("fov_truncated") is True)
    observed_phases=Counter(frame_phase(r) for r in frames)
    return frames,dense,summary,dict(frame_count=len(frames),physics_truth_rows=len(dense),
                rendered_phases={p:observed_phases[p] for p in PHASES},
                geometry_check_counts=dict(compared),occlusion_source_pixels=dict(occlusion_sources))


def same_resets(root,left,right):
    f1,d1,s1,_=left
    f2,d2,s2,_=right
    a=tuple([len(f1),len(d1)])
    b=tuple([len(f2),len(d2)])
    if a!=b:
        return {"length_matches":False,"left":a,"right":b,
                "detail":"different render/physics counts, no forced reindex"}
    times_and_phase=all(all(x.get(k)==y.get(k) for k in IDENTITY_FIELDS) for x,y in zip(f1,f2))
    poses=Counter()
    for x,y in zip(d1,d2):
        # Wall time, trial identifier and formatting intentionally differ.
        for k in set(x).intersection(y):
            if k in ("timestamp_sim","phase","simulation_phase","qpos","qvel","robot_joint_state",
                     "gripper_opening","object_pose_gt","contact_state_gt","left_contact_force_gt","right_contact_force_gt"):
                poses[k+"_equal"] += int(x[k]==y[k])
    pixel_hash={}
    if times_and_phase:
        for key in PIXEL_FIELDS:
            pixel_hash[key]=sum(sha(path_for(root,a[key]))==sha(path_for(root,b[key])) for a,b in zip(f1,f2))
    return dict(length_matches=True,identical_frame_time_phase_identity=times_and_phase,
                frame_count=len(f1),dense_count=len(d1),dense_equal_by_field=dict(poses),
                identical_file_sha_counts=pixel_hash)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,required=True)
    ap.add_argument("--trial",action="append",required=True)
    a=ap.parse_args()
    root=a.root.resolve(strict=True)
    verify(root)
    data={name:trial(root,name) for name in a.trial}
    comparison=same_resets(root,*data.values()) if len(data)==2 else None
    result=dict(trials={name:record[-1] for name,record in data.items()},
           independent_repeat=comparison,source_only=True)
    save(root/RESULT/"statistics"/"physical_and_render_validation.json",result)
    print(json.dumps(result,ensure_ascii=False))


if __name__=="__main__":
    main()
