"""Run frozen coverage policies on TRACK-01 observations, then seal before scoring."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np

from quality_gate import Gate

THESIS=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VERSIONS=THESIS/"versions"
TRACK=VERSIONS/"SIM-VT-TRACK-01_20261119T072254Z_4f4936"
REFERENCES={
    "VT":VERSIONS/"SIM-E03-B-VT-01_20261119T024013Z_06829a",
    "COOBS":VERSIONS/"SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301",
    "ROI":VERSIONS/"SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62",
    "PRIOR":VERSIONS/"SIM-E03-B-VT-01-PRIOR_20261119T042925Z_5343bf",
    "E02B":VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab",
}
FRAME_KEYS={"frame_id","source_step","source_time_s","delivery_step","delivery_time_s","camera_pose","camera_intrinsics",
    "prediction_valid","detection_scheduled","regular_sample","rgbd_available","bbox_xywh","confidence",
    "predicted_support_depth_valid_ratio","rgb","depth","support_mask","prediction_mask",
    "delivery_scope","native_camera","ingest_allowed","archive_event_only","nominal_detection_status","accepted_detector_anchor"}


def now():
    return datetime.now(timezone.utc).isoformat()


def need(ok,msg):
    if not ok:
        raise RuntimeError(msg)


def sha(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as f:
        for b in iter(lambda:f.read(1<<20),b""):
            h.update(b)
    return h.hexdigest()


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def rows(p):
    with Path(p).open(encoding="utf-8") as f:
        return [json.loads(l) for l in f if l.strip()]


def dump(p,data):
    with Path(p).open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def inventory(folder):
    return dict(l.split("  ",1)[::-1] for l in (folder/"SHA256SUMS").read_text().splitlines())


def mount(root):
    need(root.parent==VERSIONS and root.name.startswith("SIM-VT-QUALITY-02_"),"Expected new SSD release")
    result=subprocess.check_output(["findmnt","-J","-T",str(VERSIONS),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"])
    record,=json.loads(result)["filesystems"]
    need(record["target"]=="/home/zhuyupei/ssd_data" and record["uuid"]=="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
         and record["fstype"]=="ext4" and "rw" in record["options"].split(","),"Wrong or nonwritable thesis drive")
    return record


def protected():
    return {str(p):sha(p) for folder in (TRACK,*REFERENCES.values()) for p in
            (folder/"SHA256SUMS",*sorted(folder.glob("*manifest.json"))) if p.is_file()}


def new(root):
    m=mount(root)
    root.mkdir(exist_ok=False)
    for name in ("configs","scripts","results","evaluation","audit","reports","logs",
                 "figures/thesis_png","figures/thesis_pdf","figures/numerical_sources"):
        (root/name).mkdir(parents=True)
    dump(root/"audit/storage.json",m)
    dump(root/"audit/immutable_archive_protection.json",protected())


def freeze(root):
    cfg=load(root/"configs/quality_protocol.json")
    need(cfg["diagnostic_mask_iou_min"]==.50 and cfg["visual_age_s"]==.20,"Original diagnostic rules changed")
    track=inventory(TRACK)
    verified={}
    def check(relative):
        path=(TRACK/relative).resolve(strict=True)
        need(TRACK in path.parents,"Input outside TRACK-01")
        if relative not in verified:
            digest=sha(path)
            need(digest==track[relative],"Source content differs: "+relative)
            verified[relative]=digest
        return path
    parent=load(check("configs/tracking_experiments.json"))
    premethod=load(check("configs/tracking_frozen.json"))
    publish=load(check("audit/prediction_seal.json"))
    asset_rec=load(check("audit/P0_input_receipt.json"))
    need(publish["pre_evaluation"] and publish["all_prediction_writers_exited"],"Historical prediction seal invalid")
    need(cfg["trials"]==[t["trial"] for t in parent["trials"]] and cfg["diagnostic_mask_iou_min"]==parent["offline_mask_iou_diagnostic_min"]
         and cfg["visual_age_s"]==premethod["visual_age_limit_s"]
         and cfg["outside_annulus_px"]==premethod["flow_window_size_px"]
         and cfg["minimum_connected_component_pixels"]==premethod["feature_block_size_px"]**2
         and cfg["border_contact_band_px"]==cfg["minimum_inward_displacement_px"]==premethod["ransac_reprojection_max_px"]
         and cfg["depth_min_m"]==premethod["depth_metric_min_m"] and cfg["depth_max_m"]==premethod["depth_metric_max_m"]
         and cfg["axial_depth_difference_floor_m"]==premethod["geometric_depth_tolerance_floor_m"]
         and cfg["axial_depth_difference_fraction"]==premethod["geometric_depth_tolerance_relative"],
         "Structural constants no longer bound to cited sources")
    group={t["trial"]:t["source_group"] for t in parent["trials"]}
    need(len(set(group.values()))==3,"Duplicated independent source identity")
    original_assets={r["released"]:r for r in asset_rec["copied_observation_payloads"]}
    originals={}
    exposed=0
    for trial in cfg["trials"]:
        fps=rows(check(f"datasets/derived/tracker_approved_index/{trial}.jsonl"))
        name=f"predictions/{trial}.jsonl"
        preds=rows(check(name))
        need(verified[name]==publish["files_sha256"][name],"Frozen prediction not from seal")
        predictions={(r["method"],r["frame_id"]):r for r in preds}
        need(len(predictions)==len(fps)*3,"Original method/frame roster differs")
        for f in fps:
            need(f["ingest_allowed"] and f["regular_sample"] and not f["archive_event_only"] and set(f)<=FRAME_KEYS
                 and f["source_step"]<=f["delivery_step"],"Excluded frame or future delivery")
            exposed+=1
            for kind in ("rgb","depth","support_mask","prediction_mask"):
                local=f[kind]
                if not local:
                    continue
                check(local)
                raw=original_assets[local]
                original=raw["archive_source"]
                if original not in originals:
                    digest=sha(original)
                    need(digest==raw["sha256"]==verified[local],"Raw original/copy mismatch")
                    originals[original]=digest
            for method in cfg["methods"]:
                r=predictions[method,f["frame_id"]]
                if r["prediction_mask"]:
                    rel=r["prediction_mask"]
                    check(rel)
                    need(verified[rel]==publish["files_sha256"][rel],"Original mask not sealed")
    need(exposed==308,"Expected exactly 308 regular exposures")
    script_names=("scripts/replay_quality.py","scripts/quality_gate.py","scripts/check_quality_synthetic.py",
                  "configs/quality_protocol.json")
    dump(root/"audit/online_preselection.json",{
        "frozen_utc":now(),"seen_sources_only":True,"development_pressure_case":"view_clip_01",
        "n_physical_source_groups":3,"source_group_ids":group,"regular_frame_count":exposed,
        "track_release":str(TRACK),"track_verified_sha256":verified,
        "original_rgbd_payloads_sha256":originals,
        "this_release_pre_run_hashes":{p:sha(root/p) for p in script_names},
        "supervision_semantics_or_arrays_read_before_gate":False,
        "supervision_in_worker":False,"study_no_tuning_after_run":True})


class CurrentFiles:
    """Restrict image reads to the exact files of the current regular exposure."""
    def __init__(self,outputs):
        self.current=set()
        self.outputs=outputs
        self.denied=0
        self.total_reads=0

    def from_frame(self,files):
        self.current={p.resolve(strict=True) for p in files if p}
        need(all(TRACK in p.parents and (TRACK/"datasets/derived/input_assets" in p.parents or
                 TRACK/"predictions/masks" in p.parents) for p in self.current),
             "Invalid observation file root")

    def handle(self,event,args):
        if event=="import":
            need(not args[0].lower().startswith(("mujoco","ultralytics","torch","rospy")),"Forbidden runtime import")
        if event in ("subprocess.Popen","socket.connect","os.system"):
            raise PermissionError("Observation subprocess cannot launch an external task or contact a device")
        if event!="open":
            return
        p,_,flags=args
        if isinstance(p,int):
            return
        p=Path(os.fsdecode(p)).resolve()
        if flags is not None and flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT):
            if self.outputs in p.parents:
                return
        elif p in self.current:
            self.total_reads+=1
            return
        self.denied+=1
        raise PermissionError("Observation read outside current whitelist: "+str(p))


def npy(path):
    with Path(path).open("rb") as f:
        return np.load(f,allow_pickle=False)


def worker(release,trial):
    before=load(release/"audit/online_preselection.json")
    cfg=load(release/"configs/quality_protocol.json")
    index=rows(TRACK/f"datasets/derived/tracker_approved_index/{trial}.jsonl")
    raw_preds=rows(TRACK/f"predictions/{trial}.jsonl")
    preds={(r["frame_id"],r["method"]):r for r in raw_preds}
    base=release/"results"
    camera_clock=["source_step","delivery_step"]
    fguard=CurrentFiles(base)
    gate=Gate(cfg)
    cv2.setNumThreads(1)
    sys.addaudithook(fguard.handle)
    try:
        (TRACK/"evaluation/frame_metrics.csv").read_bytes()
    except PermissionError:
        attempted_probe_denied=True
    else:
        raise RuntimeError("Supervision embargo not enforced")
    started=time.perf_counter()
    last_delivery=-1
    seen=set()
    outfile=base/(trial+".jsonl")
    with outfile.open("x",encoding="utf-8") as output:
        for f in index:
            fid=f["frame_id"]
            need(f["regular_sample"] and f["ingest_allowed"] and not f["archive_event_only"] and
                 fid not in seen and f["source_step"]<=f["delivery_step"] and f["delivery_step"]>last_delivery,
                 "Exposure order, delivery or duplicate issue")
            rs=[preds[fid,m] for m in cfg["methods"]]
            paths=[TRACK/f[key] for key in ("rgb","depth","support_mask")]
            masks=[TRACK/r["prediction_mask"] if r["prediction_mask"] else None for r in rs]
            fguard.from_frame(paths+masks)
            encoded=np.frombuffer(paths[0].read_bytes(),dtype=np.uint8)
            image=cv2.imdecode(encoded,cv2.IMREAD_COLOR)
            depth,support=npy(paths[1]),npy(paths[2])
            need(image is not None and image.shape[:2]==depth.shape==support.shape and support.dtype==np.bool_,
                 "Observation decode/raster mismatch")
            for r,mp in zip(rs,masks):
                need(all(r[k]==f[k] for k in camera_clock),"Original tracker result identity mismatch")
                mask=npy(mp) if mp else None
                need(mask is None or (mask.shape==depth.shape and mask.dtype==np.bool_),"Invalid original mask")
                policy,candidate=gate.step(r["method"],r,f,image,depth,support,mask)
                candidate_path=None
                if candidate.any():
                    p=base/"outside_support_masks"/trial/r["method"]/(f"{fid:06d}.npy")
                    p.parent.mkdir(parents=True,exist_ok=True)
                    with p.open("xb") as stream:
                        np.save(stream,candidate,allow_pickle=False)
                    candidate_path=p.relative_to(release).as_posix()
                keep=("frame_id","source_step","source_time_s","delivery_step","delivery_time_s",
                      "method","detector_valid","tracker_valid","last_detector_success_time",
                      "visual_observation_age","evidence_source_step","evidence_delivery_step","evidence_kind",
                      "is_new_observation","prediction_mask","current_depth_valid","current_rgb_valid","visual_quality_status")
                x={k:r[k] for k in keep}
                x.update(policy)
                x.update({"trial":trial,"source_group":before["source_group_ids"][trial],"outside_support_mask":candidate_path,
                          "original_diagnostics":r["diagnostics"],"actual_online_handoff_measured":False,
                          "clock_scope":"nominal archived replay"})
                output.write(json.dumps(x,ensure_ascii=False,allow_nan=False)+"\n")
            last_delivery=f["delivery_step"]
            seen.add(fid)
    need(fguard.denied==1 and attempted_probe_denied,"Unexpected attempted non-observation read")
    dump(base/(trial+"_isolation.json"),{"trial":trial,"supervision_read_probe_denied":True,
        "regular_frames":len(seen),"observation_file_opens":fguard.total_reads,
        "other_denied_reads":fguard.denied-1,"elapsed_wall_s":time.perf_counter()-started,
        "opencv":cv2.__version__,"numpy":np.__version__,"python":sys.version.split()[0]})


def run(root):
    frozen=root/"audit/online_preselection.json"
    f=load(frozen)
    for name,expected in f["this_release_pre_run_hashes"].items():
        need(sha(root/name)==expected,"Pre-run configuration or code changed: "+name)
    for name,expected in f["track_verified_sha256"].items():
        need(sha(TRACK/name)==expected,"Verified input changed: "+name)
    cfg=load(root/"configs/quality_protocol.json")
    env={**os.environ,"PYTHONDONTWRITEBYTECODE":"1","OPENBLAS_NUM_THREADS":"1","OMP_NUM_THREADS":"1"}
    for trial in cfg["trials"]:
        print("Replaying archived exposure quality once:",trial,flush=True)
        subprocess.run([sys.executable,"-B",str(root/"scripts/replay_quality.py"),"--root",str(root),"--worker",trial],
                       check=True,env=env,cwd=root)
    file=root/"results/quality_decisions.jsonl"
    count=0
    with file.open("xb") as joined:
        for n in cfg["trials"]:
            with (root/"results"/(n+".jsonl")).open("rb") as src:
                for line in src:
                    joined.write(line)
                    count+=1
    need(count==616,"Wrong number of policy source/method rows")
    original=sorted(p for p in (root/"results").rglob("*") if p.is_file())
    dump(root/"audit/online_decision_seal.json",{
        "sealed_utc":now(),"files_sha256":{p.relative_to(root).as_posix():sha(p) for p in original},
        "all_writers_exited":True,"supervision_loaded":False,"pre_evaluation":True,"output_rows":count,
        "config_sha256":sha(root/"configs/quality_protocol.json"),"preselection_sha256":sha(frozen),
        "source_prediction_seal_sha256":sha(TRACK/"audit/prediction_seal.json"),
        "new_mj_steps":0,"new_yolo_calls":0,"n_original_exposures":308})
    print("Sealed",count,"quality rows",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    g=p.add_mutually_exclusive_group()
    g.add_argument("--new",action="store_true")
    g.add_argument("--freeze",action="store_true")
    g.add_argument("--worker")
    a=p.parse_args()
    root=a.root.resolve()
    if a.new:
        new(root)
    elif a.freeze:
        freeze(root)
    elif a.worker:
        worker(root,a.worker)
    else:
        run(root)
