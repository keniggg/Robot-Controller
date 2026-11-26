"""Read and verify the sealed SIM-E01 baseline without importing MuJoCo or writing inputs."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image

PHASES = ["S0", "S1", "S2", "S3", "S4"]
TALLY = ["none", "left_only", "right_only", "bilateral"]
STATES = ["left_contact_gt", "right_contact_gt", "left_contact_force_gt",
          "right_contact_force_gt", "contact_position_gt", "contact_state_gt",
          "slip_state_gt", "slip_label_validity"]


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as f:
        return [json.loads(row) for row in f]


def check_seal(root):
    seals = {}
    for row in (root/"SHA256SUMS").read_text().splitlines():
        digest, name = row.split("  ", 1)
        p = (root/name).resolve(strict=True)
        p.relative_to(root)
        if name in seals or sha(p) != digest:
            raise ValueError(f"Duplicate or changed frozen entry: {name}")
        seals[name] = digest
    manifest = read(root/"sim_e01_experiment_manifest.json")
    assert manifest["file_count"] == len(manifest["files"]) == len(seals)-1
    assert seals == {**manifest["files"],"sim_e01_experiment_manifest.json":
                     sha(root/"sim_e01_experiment_manifest.json")}
    return manifest, seals


def check_trial(root, trial, seals, model, config_path):
    cal = root/f"datasets/SIM_E01/physics_truth/{trial}"
    data = root/f"datasets/SIM_E01/annotations/{trial}"
    trial_conf = read(cal/"trial_config.json")
    summary = read(cal/"summary.json")
    useful = {k: trial_conf[k] for k in ("model_path","model_sha256","physics_config_sha256",
                                        "static_preflight_sha256","dt_s","nominal_camera_fps")}
    assert useful["model_path"] == model["model_path"] and useful["model_sha256"] == model["model_sha256"]
    assert useful["model_sha256"] == seals[useful["model_path"]]
    assert useful["physics_config_sha256"] == seals[config_path]
    assert trial_conf["initial_state_count"] == 1 and trial_conf["expected_state_writes_during_run"] == 0
    assert summary["phase_pass"] == dict.fromkeys(PHASES,True) and summary["failure"] is None
    assert (cal/"sample_states.npz").is_file()
    for name,digest in summary["files"].items():
        assert digest == seals[str((cal/name).relative_to(root))]
    dense, samples, frames, unified = [lines(p) for p in (cal/"steps.jsonl", cal/"sampled_steps.jsonl",
                                data/"frames.jsonl", data/"multimodal_frames.jsonl")]
    assert len(dense) == summary["actual_mj_step_count"]+1 == 10247
    assert len(samples) == len(frames) == len(unified) == summary["sampling_frames"] == 317
    assert all(i==row["step"] and abs(row["timestamp_sim"]-i*useful["dt_s"])<1e-10
               for i,row in enumerate(dense))
    for i, (sample, frame, uni) in enumerate(zip(samples,frames,unified)):
        tag = (summary["run_id"], trial, i, frame["step"], frame["timestamp_sim"])
        assert tag == (sample["run_id"],sample["trial_id"],sample["frame_id"],sample["step"],sample["timestamp_sim"])
        assert tag == (uni["run_id"],uni["trial_id"],uni["frame_id"],uni["physics_step"],uni["timestamp_sim"])
        physical = dense[frame["step"]]
        assert frame["simulation_phase"] == sample["simulation_phase"] == uni["simulation_phase"] == physical["simulation_phase"]
        for k in STATES:
            assert frame[k] == sample[k] == uni["simulation_contact_truth"][k] == physical[k]
        assert uni["tactile_observation_placeholder"] == {"available":False,"source":"not_generated"}
        ck = frame["camera_intrinsics"]
        assert ck["width"] == 653 and ck["height"] == 489 and ck["depth_unit"] == "m"
        vo = uni["visual_observation"]
        assert vo["camera_intrinsics"] == ck
        for k in ("rgb_path","depth_path","depth_support_mask"):
            assert frame[k] == vo[k] and frame[k] in seals
        for k in ("gt_projected_mask","gt_visible_mask"):
            assert frame[k] == uni["simulation_visual_truth"][k] and frame[k] in seals
        with Image.open(root/frame["rgb_path"]) as img:
            img.load()
            assert img.size == (653,489) and img.mode == "RGB"
        depth = np.load(root/frame["depth_path"],allow_pickle=False)
        assert depth.shape == (489,653) and depth.dtype == np.float32
        assert np.all(np.isfinite(depth)) and np.all(depth>=0)
    placements = []
    for k in ("left_first_contact","right_first_contact","S4","S4_confirmed"):
        event = summary["events"][k]
        row = dense[event["step"]]
        assert event["timestamp_sim"] == row["timestamp_sim"]
        placements.append(dict(event=k,step=event["step"],timestamp_sim_s=event["timestamp_sim"],
                               state=row["contact_state_gt"],left_force_n=row["left_contact_force_gt"],
                               right_force_n=row["right_contact_force_gt"], position=row["contact_position_gt"]))
    assert all(r["contact_state_gt"] in TALLY for r in dense)
    assert all(r["slip_state_gt"]=="unknown" and r["slip_label_validity"] is False for r in dense)
    assert all(r["object_id"]=="CARTON_REAL_001" for r in dense)
    evidence = dict(trial_id=trial,physical_steps=summary["actual_mj_step_count"],physical_rows=len(dense),
                    frame_rows=len(frames),dict_camera_intrinsics=frames[0]["camera_intrinsics"],
                    verified_frame_join_fields=["run_id","trial_id","frame_id","physics_step","timestamp_sim"],
                    sampled_phase_counts=Counter(r["simulation_phase"] for r in frames),
                    sampled_contact_states=Counter(r["contact_state_gt"] for r in frames),
                    dense_contact_states=Counter(r["contact_state_gt"] for r in dense),
                    events=placements,final_bilateral_hold_s=summary["final_bilateral_hold_s"],
                    contact_truth_scope="MuJoCo simulated mechanics only")
    return evidence, useful, dense, frames


def main(root):
    manifest,seals = check_seal(root)
    prefix = "models/SIM_E01/carton_nominal/"
    config_path = prefix+"physics_config.json"
    config=read(root/config_path)
    model=config["model"]
    ctrl_path=config["control_path"]
    assert ctrl_path in seals and model["object_id"]=="CARTON_REAL_001"
    assert config["expected_order"]==PHASES
    node = ET.parse(root/model["model_path"]).getroot()
    camera = node.find(".//camera[@name='unknown_rgbd']")
    assert camera is not None
    with np.load(root/ctrl_path,allow_pickle=False) as f:
        ctrl_schema = {k: list(f[k].shape) for k in f.files}
        assert np.isfinite(f["ctrl"]).all() and f["ctrl"].shape==(10246,8)
    tr=[check_trial(root,t,seals,model,config_path) for t in ("nominal_01","nominal_02")]
    assert tr[0][1]==tr[1][1]
    skip={"trial_id","timestamp_wall","wall_timestamp_utc","wall_timestamp","wall_time_s"}
    dense_a,dense_b=tr[0][2],tr[1][2]
    assert all({k:v for k,v in a.items() if k not in skip} ==
               {k:v for k,v in b.items() if k not in skip} for a,b in zip(dense_a,dense_b))
    equal = {}
    for k in ("rgb_path","depth_path","gt_projected_mask","gt_visible_mask","scene_path","depth_support_mask"):
        equal[k] = sum(seals[a[k]]==seals[b[k]] for a,b in zip(tr[0][3],tr[1][3]))
        assert equal[k]==317
    result = dict(status="verified_readonly",sealed_files_verified=len(seals),
                  sha256sums_file_sha256=sha(root/"SHA256SUMS"),
                  experiment_manifest_sha256=seals["sim_e01_experiment_manifest.json"],
                  object_id=manifest["object_id"],model_scope=dict(
                     visual_grade=model["visual_model_grade"],geometry_grade=model["geometry_scale_grade"],
                     physics_grade=model["physics_proxy_grade"],real_hardware_validated=False),
                  model_and_control={**tr[0][1],"control_path":ctrl_path,"control_sha256":seals[ctrl_path],
                     "control_shape_by_key":ctrl_schema,"random_seed":config["seed"],
                     "start_state_sha256":seals[prefix+"static_initial.npz"]},
                  camera_xml_attributes=dict(camera.attrib),trials=[x[0] for x in tr],
                  dense_nominal_repeat_equal_rows=len(dense_a),image_data_repeat_sha_matches=equal,
                  mj_step_calls=0,source_calibration_assessed=False)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",required=True,type=Path)
    main(parser.parse_args().root.resolve(strict=True))
