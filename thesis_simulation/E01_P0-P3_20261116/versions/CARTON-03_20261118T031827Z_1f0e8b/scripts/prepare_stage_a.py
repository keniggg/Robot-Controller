"""Freeze CARTON-03 inputs and prepare the blind, original-pixel annotation pack."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
C01 = BASE / "versions/CARTON-01_20261118T012933Z_fba230"
C02 = BASE / "versions/CARTON-02_20261118T022156Z_a42072"
P3R = BASE / "versions/P3-R_20261117_161035Z_f0056b"
REPO = Path("/home/zhuyupei/alicia_wa_full")
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
WEIGHTS = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
VIEWS = ("A", "repeat", "B")
WIDTH, HEIGHT = 653, 489
DOMAIN = "rectified_color_optical_653x489"


def hash_file(path):
    hasher = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            hasher.update(block)
    return hasher.hexdigest()


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def write_csv(path, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def repo_state():
    env = dict(os.environ, GIT_OPTIONAL_LOCKS="0")
    flags = {"commit": ["rev-parse", "HEAD"], "status": ["status", "--porcelain=v1"]}
    return {k: subprocess.check_output(["git", "-C", str(REPO), *v], text=True, env=env, cwd="/tmp")
            for k, v in flags.items()}


def ssd(path):
    info = json.loads(subprocess.check_output(
        ["findmnt", "-J", "-T", str(path), "-o", "TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],
        cwd="/tmp", text=True))["filesystems"][0]
    if (info["uuid"] != SSD_UUID or info["target"] != "/home/zhuyupei/ssd_data"
            or info["fstype"] != "ext4" or "rw" not in info["options"].split(",")):
        raise RuntimeError(f"SSD identity or write mode mismatch: {info}")
    if shutil.disk_usage(path).free < 512 * 1024**2:
        raise RuntimeError("Insufficient free space")
    return info


def require_root(root):
    if root.parent != BASE / "versions" or not root.name.startswith("CARTON-03_"):
        raise ValueError("Expected independently versioned CARTON-03 SSD root")
    binding = read_json(root / "source_snapshot/storage_binding.json")
    observed = ssd(root)
    for k in ("uuid","source","target","fstype"):
        if binding["mount"][k] != observed[k]:
            raise RuntimeError("SSD storage identity changed")
    return observed


def freeze(root):
    anchors = {}

    def record(path, role, digest=None):
        path = Path(path).resolve(strict=True)
        current = hash_file(path)
        if digest is not None and digest != current:
            raise ValueError(f"Historical content mismatch {path}")
        anchors[str(path)] = dict(role=role, sha256=current, bytes=path.stat().st_size)

    for directory, name, role in [
        (C01, "carton_experiment_manifest.json", "CARTON-01"),
        (C02, "carton02_experiment_manifest.json", "CARTON-02"),
    ]:
        entry = directory / name
        for relative, digest in read_json(entry)["files"].items():
            record(directory / relative, role, digest)
        record(entry, role)
        record(directory / "SHA256SUMS", role)
    for directory, role in ((BASE, "P0–P3 key"), (P3R, "P3-R key")):
        files = [directory / n for n in ("experiment_manifest.json", "figure_manifest.json", "data_lineage.csv")]
        files.extend(sorted((directory / "reports").glob("*.md")))
        for f in files:
            record(f, role)
    selected = BASE / "camera_history/inventory/selected_copy_manifest.json"
    record(selected, "source RGB-D selection")
    for entry in read_json(selected)["files"]:
        record(entry["source_path"], "original RGB-D/metadata", entry["sha256"])
        record(BASE / entry["copy_path"], "parent verified RGB-D copy", entry["sha256"])
    weights = read_json(C01/"datasets/carton_predictions/real/runtime.json")["weights_path"]
    record(weights, "frozen YOLO weights", WEIGHTS)
    write_json(root / "source_snapshot/frozen_inputs.json",
               dict(count=len(anchors), sources=anchors, repository=repo_state()))


def copy_verified(source, target, expected):
    if hash_file(source) != expected:
        raise ValueError(f"Unexpected source hash {source}")
    if target.exists():
        raise FileExistsError(target)
    shutil.copyfile(source, target)
    if hash_file(target) != expected:
        raise ValueError(f"Lossless copy validation failed {target}")


def keyed(rows, name):
    out = {i["sample_id"]: i for i in rows}
    if len(out) != len(rows):
        raise ValueError(f"Duplicate sample identity in {name}")
    return out


def pack(root):
    from PIL import Image
    import numpy as np

    q = C01 / "datasets/carton_predictions/real"
    prediction_manifest = q / "predictions.json"
    prediction_manifest_hash = hash_file(prediction_manifest)
    pred = keyed(read_json(prediction_manifest), "predictor")
    rec = keyed(read_json(C01 / "datasets/carton_real/index.json"), "real index")
    if set(rec) != set(pred) or len(rec) != 30:
        raise ValueError("Expected matching 30 unique frame records")
    audit = {}
    with (C02 / "annotations/manual_review/index.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            key = (row["burst"], row["frame_id"])
            if key in audit:
                raise ValueError(f"Duplicate CARTON-02 review key {key}")
            audit[key] = row
    expected_frozen = read_json(root / "source_snapshot/frozen_inputs.json")["sources"]
    geometry_results = root / "results"
    runtime = read_json(q / "runtime.json")
    params = runtime["parameters"]
    if {k: params[k] for k in ("conf", "iou", "imgsz", "target_class")} != {
            "conf":.50, "iou":.45, "imgsz":640, "target_class":"carton"} or runtime["weights_sha256"] != WEIGHTS:
        raise ValueError("Unexpected frozen model/config")
    groups = {v:[] for v in VIEWS}
    for sample in rec.values():
        view = sample["burst"].split("_",1)[0]
        groups[view].append(sample)
    output = root / "annotation_task"
    images = output / "images"
    reports, lineage, index, statuses = [], [], [], []
    known_k = None
    for view in VIEWS:
        samples = sorted(groups[view], key=lambda s:s["frame_id"])
        if [s["frame_id"] for s in samples] != [f"{i:06d}" for i in range(10)]:
            raise ValueError(f"Unexpected frame sequence {view}")
        for sample in samples:
            old = pred[sample["sample_id"]]
            burst = sample["burst"]
            frame = sample["frame_id"]
            orig_ref = sample["origin"]["rgb.png"]
            orig = Path(orig_ref["source_path"])
            metaref = sample["origin"]["metadata.json"]
            meta_path = Path(metaref["source_path"])
            up_path = Path(sample["origin"]["upstream_metadata.json"]["source_path"])
            metadata = read_json(meta_path)
            upstream = read_json(up_path)
            if hash_file(meta_path) != metaref["sha256"] or hash_file(up_path) != sample["origin"]["upstream_metadata.json"]["sha256"]:
                raise ValueError("Frame metadata hash changed")
            sdk_profile = upstream["profile"]
            K = metadata["geometry"]["K"]
            if known_k is None:
                known_k = K
            if K != known_k:
                raise ValueError("Mixed camera intrinsics in selected dataset")
            expected = orig_ref["sha256"]
            input_path = C01 / old["rgb_path"]
            if old["input_sha256"] != expected or hash_file(input_path) != expected or sample["rgb_path"] != old["rgb_path"]:
                raise ValueError(f"Wrong inference RGB for {sample['sample_id']}")
            prior_review = audit[burst, frame]
            if prior_review["rgb_input_sha256"] != expected or prior_review["annotation_status"] != "pending_review":
                raise ValueError(f"CARTON-02 review provenance disagrees for {sample['sample_id']}")
            if old["yolo_weights_sha256"] != WEIGHTS:
                raise ValueError("Wrong prediction weights")
            with Image.open(orig) as im:
                im.load()
                if im.size != (WIDTH, HEIGHT) or im.format != "PNG" or im.mode != "RGB":
                    raise ValueError("Unexpected original RGB bitmap")
            pred_path = C01 / old["predicted_mask_path"] if old["predicted_mask_path"] else None
            pred_hash = None
            if pred_path is not None:
                pred_hash = hash_file(pred_path)
                mask = np.load(pred_path, allow_pickle=False)
                inside = (pred_hash == expected_frozen[str(pred_path)]["sha256"]
                          and mask.shape == (HEIGHT,WIDTH) and mask.dtype == np.bool_
                          and mask.any() and int(mask.sum()) == old["mask_pixels"]
                          and old["status"]=="detected" and old["class_id"]==0 and old["class_name"]=="carton")
                if not inside:
                    raise ValueError(f"Unexpected frozen mask {pred_path}")
                y,x = np.nonzero(mask)
                if [int(round(float(x.mean()))), int(round(float(y.mean())))] != old["centroid_xy"]:
                    raise ValueError(f"Prediction centroid changed: {pred_path}")
            elif old["status"]!="no_detection" or old["mask_pixels"]!=0:
                raise ValueError("Missing prediction file on a detected frame")
            image_id = f"{view}_{frame}"
            file = images / f"{image_id}.png"
            copy_verified(orig, file, expected)
            geometry = metadata["geometry"]
            intrinsic = geometry["intrinsics"]
            scale = upstream["depth_scale_m_per_unit"]
            if (intrinsic["width"],intrinsic["height"]) != (WIDTH,HEIGHT) or any(intrinsic["coeffs"]):
                raise ValueError("Wrong image domain for annotation")
            expected_json = f"annotations/round_01/{image_id}.json"
            rgb_ns = metadata["rgb"]["stamp_ns"]
            ref_ns = metadata["geometry_reference_stamp_ns"]
            relative_file = str(file.relative_to(root))
            index.append(dict(image_id=image_id, burst_id=burst, frame_id=frame,
                annotation_order=len(index)+1, image_path=relative_file, width=WIDTH, height=HEIGHT,
                image_sha256=expected, image_domain=DOMAIN, expected_json_path=expected_json))
            statuses.append(dict(image_id=image_id, burst_id=burst, frame_id=frame,
                visible_status="", visibility_cause="", annotator_confidence="",
                annotation_completed="false", ignore_region_present="", notes=""))
            lineage.append(dict(image_id=image_id, burst_id=burst, frame_id=frame,
                original_image_path=str(orig), original_image_sha256=expected,
                annotation_image_path=relative_file, annotation_image_sha256=expected,
                annotation_path="",annotation_sha256="",expected_annotation_path=expected_json,
                prediction_path=str(pred_path or ""),prediction_sha256=pred_hash or "",
                prediction_manifest_path=str(prediction_manifest),prediction_manifest_sha256=prediction_manifest_hash,
                image_domain=DOMAIN, evaluation_status="pending_human_annotation"))
            reports.append(dict(image_id=image_id, original_rgb_path=str(orig), sample_id=sample["sample_id"],
                input_rgb_path=str(input_path), input_rgb_sha256=expected, masks_output_original_shape=bool(pred_path),
                prediction_path=str(pred_path or ""), prediction_sha256=pred_hash or "",
                prediction_status=old["status"], mask_pixels=old["mask_pixels"], domain=DOMAIN,
                width=WIDTH,height=HEIGHT,geometry_reference_stamp_ns=ref_ns,rgb_source_stamp_ns=rgb_ns,
                sdk_profile_json=json.dumps(sdk_profile, sort_keys=True, ensure_ascii=False),
                rectified_intrinsics=json.dumps(intrinsic, sort_keys=True), rectified_K=json.dumps(K),
                depth_scale_m=scale, original_metadata_path=str(meta_path),
                original_metadata_sha256=hash_file(meta_path),upstream_metadata_path=str(up_path),
                upstream_metadata_sha256=hash_file(up_path)))
    if len(audit)!=30 or len(index)!=30:
        raise ValueError("Incomplete review materials")
    write_csv(output / "annotation_index.csv", index)
    write_csv(output / "annotation_status.csv", statuses)
    initial = root / "source_snapshot/annotation_status_initial.csv"
    copy_verified(output/"annotation_status.csv",initial,hash_file(output/"annotation_status.csv"))
    write_csv(geometry_results / "annotation_coordinate_audit.csv", reports)
    write_csv(root / "carton03_data_lineage.csv", lineage)
    write_json(root/"carton03_annotation_manifest.json", dict(schema="carton03_annotation_phase_a_v1",
        version=root.name, target="CARTON_REAL_001", views=list(VIEWS), image_count=len(index),
        canvas_pixels=[WIDTH,HEIGHT], image_domain=DOMAIN, annotation_state="pending_human_annotation", completed_count=0,
        GT_ready=False, annotations_created=False, no_prediction_overlays=True,
        scale_and_time_scope="saved acquisition, not exposure-clock calibration",
        source_carton01=str(C01), source_carton02=str(C02), RGB_only_task="annotation_task/images",
        initial_status_snapshot=dict(path=str(initial.relative_to(root)),sha256=hash_file(initial)),
        annotation_output="annotations/round_01", images=index))
    write_json(root/"carton03_evaluation_manifest.json", dict(schema="carton03_evaluation_pending_v1",
        state="unavailable_pending_user_confirmed_GT", phase_B_started=False,
        GT_files=0, metrics_file=None, model_weights_sha256=WEIGHTS,
        frozen_parameters=params, historical_predictions=str(prediction_manifest),
        historical_predictions_sha256=prediction_manifest_hash,
        rule="Only evaluate after 30 human annotation files and corresponding status records are completed and user confirms.",
        config="evaluation_config.yaml"))
    figures = ["人工标注总览","GT 与 YOLO 叠加","逐帧 IoU","Precision、Recall、Dice","Boundary F-score",
               "掩码中心误差","掩码面积相对误差","GT 区域深度质量","静态观测时间线",
               "repeat 末帧案例","B 视点案例","人工复标重复性"]
    write_json(root/"carton03_figure_manifest.json", dict(schema="carton03_figure_pending_v1",
        figure_generation_started=False, status="unavailable_pending_GT", outputs=[],
        figures=[dict(figure_id=f"CARTON-03-F{i:02d}", title=t,file_count=0,status="unavailable_pending_GT")
                 for i,t in enumerate(figures,1)]))
    print(json.dumps(dict(images=len(index), burned_annotation_overlays=0, reviewed_gt=0,
        checks={view:{'rows': len(groups[view]),
                      'accepted_frozen':sum(pred[x['sample_id']]['status']=='detected' for x in groups[view])}
                for view in VIEWS}), ensure_ascii=False),flush=True)


def bootstrap(attachment):
    mount = ssd(BASE / "versions")
    now = datetime.now(timezone.utc)
    root = BASE / "versions" / ("CARTON-03_" + now.strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:6])
    root.mkdir()
    for relative in ("source_snapshot", "scripts", "results", "reports", "logs", "annotation_task/images",
                     "annotation_task/instructions", "annotations/round_01", "environment"):
        (root/relative).mkdir(parents=True)
    write_json(root / "source_snapshot/storage_binding.json",
               dict(selected_backend="ssd",root=str(root),mount=mount,created_at_utc=now.isoformat(),
                    free_bytes=shutil.disk_usage(root).free))
    shutil.copyfile(attachment,root/"source_snapshot/任务原文.txt")
    shutil.copyfile(__file__,root/"scripts/prepare_stage_a.py")
    print(str(root),flush=True)
    os.chdir(root/"logs")
    freeze(root)
    pack(root)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task",type=Path, required=True)
    bootstrap(parser.parse_args().task.resolve(strict=True))
