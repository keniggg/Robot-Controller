"""Run unmodified frozen CARTON inference over a sealed zero-step render receipt."""
import argparse
import csv
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys

import numpy as np

from gate1_static_replay import read, read_rows, require, sha, write


def screen(replay, COOBS):
    receipt = read(replay/"static_render_receipt.json")
    require(receipt["actual_mj_step_calls"] == 0 and receipt["new_dynamic_trials"] == 0, "Not a static receipt")
    spec = read(COOBS/"configs/screen_contact_frozen.json")
    p_path = Path(spec["perception"]["path"])
    require(sha(p_path) == spec["perception"]["sha256"], "Frozen caller SHA mismatch")
    diag = Path(spec["diagnostic"]["path"])
    require(sha(diag) == spec["diagnostic"]["sha256"], "Frozen diagnostic scope changed")
    diagnostic = read(diag)
    e02b = COOBS.parent/"SIM-E02-B_20261118T082354Z_1ba6ab"
    trial = receipt["trial"]
    frame_source = Path("datasets/SIM_E02_B/annotations")/trial/"frames.jsonl"
    anchor = sha(e02b/frame_source)
    require(anchor == receipt["inputs_with_original_hash"][frame_source.as_posix()], "Unbound original RGB-D camera intrinsics")
    frame_index = read_rows(e02b/frame_source)
    inventory = dict(line.split("  ",1)[::-1] for line in (e02b/"SHA256SUMS").read_text().splitlines())
    support = Path(frame_index[0]["depth_support_mask"])
    require(sha(e02b/support) == inventory[support.as_posix()], "Frozen ideal depth support changed")

    output = replay/"inference"
    output.mkdir()
    (output/"masks").mkdir()
    runtime = replay/"frozen_runtime"
    runtime.mkdir()
    os.chdir(runtime)
    for env, name in [("YOLO_CONFIG_DIR","yolo"),("XDG_CACHE_HOME","cache"),("MPLCONFIGDIR","mpl"),("TORCH_HOME","torch")]:
        child=runtime/name
        child.mkdir()
        os.environ[env]=str(child)
    os.environ["YOLO_OFFLINE"]="true"
    sys.dont_write_bytecode = True
    loader = importlib.util.spec_from_file_location("vt_static_frozen_perception",p_path)
    perception = importlib.util.module_from_spec(loader)
    sys.modules[loader.name]=perception
    loader.loader.exec_module(perception)
    detector = perception.FrozenDetector(COOBS)
    local_support = replay/"observations/depth_support.npy"
    shutil.copyfile(e02b/support, local_support)
    require(sha(local_support) == inventory[support.as_posix()], "Copied ideal depth support changed")
    candidate_states = receipt["candidate_observations"]
    pred_rows = []
    pred_file = output/"predictions.jsonl"
    with pred_file.open("x",encoding="utf-8") as handle:
        for candidate in candidate_states:
            i = candidate["frame_id"]
            rgb = candidate["rgb"]
            depth = candidate["depth"]
            require(sha(replay/rgb) == candidate["rgb_sha256"] and sha(replay/depth) == candidate["depth_sha256"],
                    "Static render inputs changed")
            meta = frame_index[i]
            frame = perception.ObservationFrame.from_row({
                "frame_id":i, "timestamp_sim":meta["timestamp_sim"], "regular_sample":meta["regular_sample"],
                "rgb_path":rgb, "depth_path":depth, "depth_support_mask":local_support.relative_to(replay).as_posix(),
                "camera_intrinsics":meta["camera_intrinsics"],
            })
            prediction, _ = perception.prediction_record(replay, output, detector, frame, True)
            perception.write_jsonl(handle,prediction)
            pred_rows.append(prediction)
    write(output/"sealed_predictions_before_evaluation.json",{
        "source_render_manifest_sha256":sha(replay/"static_render_receipt.json"),
        "prediction_file_sha256":sha(pred_file),"frozen_inference":detector.provenance,
        "prediction_count":len(pred_rows),"actual_mj_step_calls":0,"online_delivery_measured":False,
        "detector_inputs_only":"full raster untouched offscreen RGB; depth and support only after output for diagnostic"})
    cells = []
    for c, prediction in zip(candidate_states, pred_rows):
        i = c["frame_id"]
        truth = read(replay/"supervision"/("%06d.json" % i))
        g = truth["geometry"]
        ratio=(prediction["depth_quality"] or {}).get("valid_depth_ratio")
        depth_pass = ratio is not None and ratio>=diagnostic["positive_visual_depth_score_candidate"]
        mask_path=prediction["predicted_mask"]
        iou=None
        if mask_path:
            p=replay/"supervision"/("%06d_visible.npy"%i)
            require(sha(p) == truth["visible_mask_sha256"], "Static held-out segmentation changed")
            visible=np.load(p,allow_pickle=False)
            mask=np.load(replay/mask_path,allow_pickle=False)
            area=np.count_nonzero(visible|mask)
            iou=float(np.count_nonzero(visible&mask)/area) if area else None
        target_pass = iou is not None and iou>=spec["frozen_offline_target_iou"]
        archived = c["archive_detection_status"]
        match = (prediction["detection_status"] == archived) if archived=="no_detection" else None
        cells.append({
            "trial":trial,"frame_id":i,"source_step":c["step"],"source_time_s":c["time_s"],"role":c["role"],
            "true_contact_offline":truth["contact_state_offline"],"geometry_status_offline":g["visibility_state"],
            "fov_truncated_offline":g["fov_truncated"],"geometry_projected_px_offline":g["projected_area_px"],
            "geometry_visible_px_offline":g["visible_area_px"],"original_detection_status":archived,
            "static_detection_status":prediction["detection_status"],"frozen_confidence":prediction["confidence"],
            "prediction_mask_pixels":prediction["mask_area"],"predicted_mask":mask_path,
            "prediction_support_depth_fraction":ratio,"prediction_depth_pass":depth_pass,"target_matching_iou_offline":iou,
            "target_matching_pass_offline":target_pass,"contact_valid_prediction":bool(target_pass and depth_pass),
            "negative_control_match":match,"inference_runtime_offline_s":prediction["prediction_time_wall_s"],
            "geometry_source_files_sha256":truth["visible_mask_sha256"],"actual_mj_step_calls":0,
        })
    with (replay/"supervision/static_screen_evaluation.csv").open("x",encoding="utf-8",newline="") as handle:
        writer=csv.DictWriter(handle,fieldnames=list(cells[0]))
        writer.writeheader()
        writer.writerows(cells)
    accepted=[c["frame_id"] for c in cells if c["contact_valid_prediction"]]
    pairs=[[a,b] for a,b in zip(accepted,accepted[1:]) if b-a==1]
    controls_ok=all(c["negative_control_match"] is not False for c in cells)
    errors=sum(p["detection_status"]=="inference_error" for p in pred_rows)
    result={"trial":trial,"actual_new_inferences":len(pred_rows),"candidate_states":len(candidate_states),
            "controls_ok":controls_ok,"consecutive_usable_pairs":pairs,"usable_contact_frames":accepted,
            "inference_errors":errors,"actual_mj_step_calls":0,"new_dynamic_trials":0,
            "static_gate_pass":bool(controls_ok and not errors and pairs),
            "online_delivery_measured":False,"decision_actual_capture_consumption_measured":False,
            "candidate_protocol_rule":"two adjacent existing physical source identities with frozen target receipt and diagnostic depth"}
    write(output/"static_screen_summary.json",result)
    print(json.dumps(result,ensure_ascii=False))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--replay",type=Path,required=True)
    cli.add_argument("--coobs-release",type=Path,required=True)
    a=cli.parse_args()
    screen(a.replay.resolve(),a.coobs_release.resolve())
