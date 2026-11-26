"""Read-only CARTON-03 Stage-A audit. No model inference or GT generation."""
import argparse
from collections import Counter
import csv
import hashlib
import importlib.util
from importlib.metadata import distribution
import json
from pathlib import Path
import pickletools
import struct
from zipfile import ZipFile

import cv2
import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def checked(path, digest):
    assert sha(path) == digest, str(path)
    return path


def vname(row):
    return row["burst"].split("_", 1)[0]


def check_layout(w, h, stride, imgsz, cv_aligned_restore):
    gain = min(imgsz / w, imgsz / h)
    used_w, used_h = round(w * gain), round(h * gain)
    model_w, model_h = used_w + (imgsz-used_w) % stride, used_h + (imgsz-used_h) % stride
    pad_x_half = (model_w-used_w)/2
    pad_y_half = (model_h-used_h)/2
    left, right = round(pad_x_half-.1), round(pad_x_half+.1)
    top, bottom = round(pad_y_half-.1), round(pad_y_half+.1)
    expected = 7 + (np.indices((used_h, used_w))[0] % 53) + (np.indices((used_h, used_w))[1] % 239)
    mask = np.zeros((model_h, model_w), np.float32)
    mask[top:top+used_h, left:left+used_w] = expected
    actual = cv_aligned_restore(mask, (h, w))
    reference = cv2.resize(expected.astype(np.float32), (w,h), interpolation=cv2.INTER_NEAREST)
    exact_center = cv2.resize(expected.astype(np.float32), (w,h), interpolation=cv2.INTER_NEAREST_EXACT)
    equal_crop = np.array_equal(actual,reference)
    assert equal_crop and actual.shape == (h,w)
    return dict(resize_gain=gain, source_shape_hw=[h,w], unpadded_shape_hw=[used_h,used_w],
                letterbox_shape_hw=[model_h,model_w], letterbox_pad_tblr=[top,bottom,left,right],
                exact_crop_resize_legacy_match=bool(equal_crop),
                nearest_index_convention_differs_from_center_aligned_for_synthetic_array=bool(
                    np.any(reference!=exact_center)),
                exact_center_is_diagnostic_only=True)


def main(prior, latest, output):
    parent = prior.parent.parent
    one_manifest = read(prior/"carton_experiment_manifest.json")["files"]
    two_manifest = read(latest/"carton02_experiment_manifest.json")["files"]

    def c1(relpath):
        return checked(prior/relpath,one_manifest[relpath])

    def c2(relpath):
        return checked(latest/relpath,two_manifest[relpath])

    preds = read(c1("datasets/carton_predictions/real/predictions.json"))
    index = read(c1("datasets/carton_real/index.json"))
    yolo_runtime = read(c1("datasets/carton_predictions/real/runtime.json"))
    cam = read_csv(c2("results/camera/camera_parameter_audit.csv"))
    tracker = read_csv(c2("results/tracking/frame_metrics.csv"))
    review = read_csv(c2("annotations/manual_review/index.csv"))
    assert len(preds) == len(index) == len(tracker) == len(cam) == len(review) == 30
    assert Counter((vname(r) for r in index)) == {"A":10, "repeat":10, "B":10}
    index = {r["sample_id"]:r for r in index}
    cam = {r["sample_id"]:r for r in cam}
    tracker = {(r["burst"],r["frame_id"]):r for r in tracker}
    review = {(r["burst"],r["frame_id"]):r for r in review}
    expected_weights = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
    weightpath = Path(yolo_runtime["weights_path"])
    assert yolo_runtime["weights_sha256"] == sha(weightpath) == expected_weights
    detector = c1("source_snapshot/yolov8_detector.py")
    assert yolo_runtime["detector_sha256"] == sha(detector)
    assert yolo_runtime["parameters"] == {
        "conf":.5,"iou":.45,"device":"cpu","imgsz":640,
        "expected_task":"segment","require_instance_mask":True,"target_class":"carton"
    }

    files = []
    class_counts = Counter()
    for row in preds:
        sample = row["sample_id"]
        original = index[sample]
        expected_view = vname(row)
        key = (row["burst"],row["frame_id"])
        assert key == (original["burst"],original["frame_id"])
        assert row["origin"]==original["origin"] and row["yolo_weights_sha256"]==expected_weights
        evidence = {"sample_id":sample,"image_id":f"{expected_view}_{row['frame_id']}",
                    "view":expected_view, "burst_id":key[0], "frame_id":key[1],
                    "image_domain":"rectified 653x489"}
        for name in ("rgb.png","depth_rectified_unfiltered.npy","metadata.json","upstream_metadata.json"):
            a = original["origin"][name]
            path = checked(Path(a["source_path"]),a["sha256"])
            checked(parent/a["copy_path"],a["sha256"])
            checked(prior/Path(row["rgb_path"]).parent/name,a["sha256"])
            evidence[f"{name}_raw_path"] = str(path)
            evidence[f"{name}_raw_sha256"] = a["sha256"]
        rgb = c1(row["rgb_path"])
        assert rgb == prior/original["rgb_path"]
        assert sha(rgb)==row["input_sha256"]==original["origin"]["rgb.png"]["sha256"]
        image = cv2.imread(str(rgb))
        source_array = rgb.parent
        raw_original = Path(original["origin"]["rgb.png"]["source_path"]).parent
        rgb_npy_path = raw_original/"rgb.npy"
        rgb_npy = np.load(rgb_npy_path, allow_pickle=False)
        metadata = read(source_array/"metadata.json")
        upstream = read(prior/row["metadata_path"])
        m_rgb = metadata["rgb"]
        assert image.shape == rgb_npy.shape == (489,653,3)
        assert image.dtype == rgb_npy.dtype == np.uint8 and np.array_equal(image,rgb_npy)
        assert m_rgb["encoding"]=="bgr8" and m_rgb["shape"]==[489,653,3]
        assert hashlib.sha256(rgb_npy.tobytes()).hexdigest()==m_rgb["data_sha256"]
        assert metadata["geometry"]["K"]==[[395.7682800292969,0,324.9961242675781],
                                            [0,395.6027526855469,250.833984375],
                                            [0,0,1]]
        assert metadata["geometry"]["intrinsics"]["width"]==653 and metadata["geometry"]["intrinsics"]["height"]==489
        pred_path = row["predicted_mask_path"]
        a2=review[key]
        tr=tracker[key]
        assert a2["annotation_status"]=="pending_review" and not read(c2(a2["labelme_template_path"]))["shapes"]
        assert sha(c2(a2["rgb_path"]))==sha(rgb)
        ca=cam[sample]
        assert ca["burst"]==key[0] and ca["frame_id"]==key[1]
        assert int(m_rgb["stamp_ns"])==int(ca["rgb_stamp_ns"])
        assert int(metadata["geometry_reference_stamp_ns"])==int(ca["geometry_stamp_ns"])==int(tr["stamp_ns"])
        assert tr["rgb_input_sha256"]==sha(rgb) and Path(tr["rgb_input_path"])==rgb
        assert not pred_path if row["status"]=="no_detection" else pred_path
        assert (tr["detection_available"]=="True")==(row["status"]=="detected")
        if pred_path:
            m = c1(pred_path)
            mask = np.load(m,allow_pickle=False)
            ix = np.nonzero(mask)
            bbox = row["bbox_xywh"]
            assert mask.shape == (489,653) and mask.dtype==np.bool_
            assert mask.sum()==row["mask_pixels"]==int(tr["mask_area_px"])
            assert round(ix[1].mean())==row["centroid_xy"][0] and round(ix[0].mean())==row["centroid_xy"][1]
            x,y,w,h=bbox
            assert x>=0 and y>=0 and x+w<=653 and y+h<=489 and w>0 and h>0
            inside = np.sum((ix[1]>=x)&(ix[1]<x+w)&(ix[0]>=y)&(ix[0]<y+h))
            assert float(inside/mask.sum())>=.8
            assert sha(m)==tr["observed_mask_sha256"] and Path(tr["observed_mask_path"])==m
            evidence["mask_path"] = str(m)
            evidence["mask_sha256"] = sha(m)
            evidence["mask_inside_rounded_bbox_fraction"] = float(inside/mask.sum())
        else:
            assert row["mask_pixels"]==0 and row["bbox_xywh"] is None
            assert not tr["observed_mask_path"]
            evidence["mask_path"] = evidence["mask_sha256"] = None
        evidence.update(status=row["status"],rgb_input_path=str(rgb),rgb_input_sha256=sha(rgb),
                        historical_rgb_npy_path=str(rgb_npy_path),historical_rgb_npy_sha256=sha(rgb_npy_path),
                        historical_rgb_npy_payload_sha256=m_rgb["data_sha256"],
                        camera_serial=ca["serial_number"],geometry_stamp_ns=ca["geometry_stamp_ns"],
                        rgb_stamp_ns=ca["rgb_stamp_ns"],depth_stamp_ns=ca["depth_stamp_ns"],
                        camera_model=ca["camera_model"], rgb_intrinsics=metadata["geometry"]["intrinsics"],
                        depth_scale_m=upstream["depth_scale_m_per_unit"])
        class_counts[(expected_view,row["status"])] += 1
        files.append(evidence)

    dist=distribution('ultralytics')
    assert dist.version==yolo_runtime["ultralytics"]
    ultra=Path(dist.locate_file("ultralytics"))
    rels=["data/augment.py","engine/model.py","engine/predictor.py","models/yolo/segment/predict.py","utils/ops.py","cfg/default.yaml"]
    source = {str(ultra/n):sha(ultra/n) for n in rels}

    with ZipFile(weightpath) as z:
        ops=list(pickletools.genops(z.read("best/data.pkl")))
        idx = next(i for i,(op,arg,pos) in enumerate(ops) if arg=="stride")
        get_value=ops[idx+1][1]
        tensor_storages=[]
        for i,(op,arg,_) in enumerate(ops):
            if arg==get_value and op.name.endswith('GET') and ops[i+1][0].name.endswith("GET"):
                identifier = next(v for o,v,_ in ops[i+1:i+11] if o.name=="BINUNICODE")
                file=f"best/data/{identifier}"
                tensor=z.read(file)
                vals=struct.unpack("<eee" if len(tensor)==6 else "<fff",tensor)
                tensor_storages.append(dict(zip_member=file,values=list(vals)))
    assert tensor_storages and all(x["values"]==[8.,16.,32.] for x in tensor_storages)
    spec=importlib.util.spec_from_file_location("frozen_detector_coordinate_audit",detector)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    prep=check_layout(653,489,32,640,module.YOLOv8ObjectDetector._restore_mask)
    assert prep["letterbox_pad_tblr"]==[0,1,0,0]
    info=dict(phase="Stage A read-only coordinate-domain audit", counts={v:{s:n for (view,s),n in class_counts.items()
              if view==v} for v in ["A","repeat","B"]}, image_count=len(files), mask_count=sum("detected"==v["status"] for v in files),
              input_source_equivalence="original PNG, parent RGB-D copy, CARTON-01 predictor input, CARTON-02 review original PNG have same bytes",
              rgb_pixel_equivalence="OpenCV BGR decode == archived historical rgb.npy; all 30 data hashes checked",
              ultralytics_runtime=yolo_runtime, installed_source_sha256=source, safe_stride_storage=tensor_storages,
              letterbox=prep,
              limitation="Only frozen deployment coordinates and conventional inverse raster verified. No new inference or original model-grid tensors reviewed. This does not establish per-pixel semantic accuracy.",
              files=files)
    with output.open("x") as f:
        json.dump(info,f,ensure_ascii=False,indent=2)
        f.write("\n")
    print(json.dumps({k:v for k,v in info.items() if k not in ("files","installed_source_sha256","ultralytics_runtime")},ensure_ascii=False))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--carton01",type=Path,required=True)
    parser.add_argument("--carton02",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    opts=parser.parse_args()
    main(opts.carton01,opts.carton02,opts.output)
