"""Run an input-allowlisted offline V0/V1/V2 worker in a separate process."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np

from stage_archives import WHITE, dump, need, now, read, rows, sha
from tracking_algorithms import TrackerSuite


class ObservationFiles:
    """The tracker may read only explicitly approved observation files."""

    def __init__(self, root, files):
        self.paths={str(p.resolve()) for p in files}
        self.sink=root/"predictions"
        self.reads=set()
        self.denied=0

    def audit(self, event, args):
        if event=="import":
            name=args[0].lower()
            need(not name.startswith(("mujoco","ultralytics","torch","rospy")),
                 "Excluded runtime import: "+name)
        if event in ("subprocess.Popen","socket.connect","os.system"):
            raise PermissionError("External execution or connection from tracker denied")
        if event!="open":
            return
        path, mode, flags=args
        if isinstance(path,int):
            return
        p=Path(os.fsdecode(path)).resolve()
        writable=flags is not None and bool(flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT))
        if writable:
            if self.sink in p.parents:
                return
        elif str(p) in self.paths:
            self.reads.add(str(p))
            return
        self.denied+=1
        raise PermissionError("Track worker file outside observation whitelist: "+str(p))

    def npy(self,path):
        with path.open("rb") as stream:
            return np.load(stream,allow_pickle=False)

    def bgr(self,path):
        data=np.frombuffer(path.read_bytes(),dtype=np.uint8)
        return cv2.imdecode(data,cv2.IMREAD_COLOR)


def approved_file(root,path):
    p=(root/path).resolve(strict=True)
    need((root/"datasets/derived/input_assets") in p.parents,"Observation asset outside frozen input folder")
    return p


def output_mask(root,trial,method,subdir,frame_id,value):
    if value is None:
        return None
    need(value.shape==(489,653) and value.dtype==np.bool_ and value.any(),"Invalid generated mask")
    path=root/"predictions"/subdir/trial/method/(f"{frame_id:06d}.npy")
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open("xb") as stream:
        np.save(stream,value,allow_pickle=False)
    return str(path.relative_to(root))


def worker(root,trial):
    cv2.setNumThreads(1)
    cfg=read(root/"configs/tracking_frozen.json")
    approved=root/"datasets/derived/tracker_approved_index"/(trial+".jsonl")
    source=list(rows(approved))
    allowed=[]
    for f in source:
        need(set(f)<=set(WHITE) and f["ingest_allowed"] and f["regular_sample"] and not f["archive_event_only"],
             "Unapproved, event-only, or non-observation fields in tracker input")
        for label in ("rgb","depth","support_mask"):
            allowed.append(approved_file(root,f[label]))
        if f["accepted_detector_anchor"]:
            need(f["prediction_valid"] and f["prediction_mask"] and f["detection_scheduled"],"Illegal anchor")
            allowed.append(approved_file(root,f["prediction_mask"]))
    suite=TrackerSuite(cfg)
    files=ObservationFiles(root,allowed)
    sys.addaudithook(files.audit)
    # Check the actual enforced file boundary before this process ingests a frame.
    try:
        (root/"audit/P0_input_receipt.json").read_bytes()
    except PermissionError:
        refusal_verified=True
    else:
        raise RuntimeError("Cannot enforce observation whitelist")
    expected_shape=(489,653)
    start=time.perf_counter()
    out=root/"predictions"/(trial+".jsonl")
    with out.open("x",encoding="utf-8") as stream:
        for f in source:
            frame_start=time.perf_counter()
            rgb=files.bgr(approved_file(root,f["rgb"]))
            depth=files.npy(approved_file(root,f["depth"]))
            support=files.npy(approved_file(root,f["support_mask"]))
            mask=files.npy(approved_file(root,f["prediction_mask"])).astype(bool) if f["accepted_detector_anchor"] else None
            need(rgb is not None and rgb.shape==expected_shape+(3,) and depth.shape==support.shape==expected_shape
                 and support.dtype==np.bool_,"Frozen raster shape/decode differs")
            outputs=suite.step(f,rgb,depth,support,mask)
            elapsed=time.perf_counter()-frame_start
            for method,(record,region) in outputs.items():
                fid=f["frame_id"]
                rejected=getattr(suite,"rejected_proposals",{}).get(method)
                need(rejected is None or not record["visual_valid"],"A valid output cannot be a rejected proposal")
                mask_path=output_mask(root,trial,method,"masks",fid,region)
                proposal=output_mask(root,trial,method,"rejected_proposals",fid,rejected)
                evidence=record["evidence_source_step"]
                ed=record["evidence_delivery_step"]
                need(evidence is None or evidence<=ed<=f["delivery_step"],"Future source in tracking")
                if record["tracker_valid"]:
                    need(evidence==f["source_step"] and not record["detector_valid"],"Update cannot masquerade as a detection")
                annotation={"trial":trial,"prediction_mask":mask_path,"proposal_mask":proposal,
                    "bbox_xywh":record["mask_bbox_xywh"],"center_uv":record["mask_center_uv"],
                    "is_new_observation":record["visual_quality_status"] in ("tracker_update","detector_seed") and record["visual_valid"],
                    "evidence_kind":"tracker" if record["tracker_valid"] else "detector" if record["detector_valid"] else
                                    "held_detector" if method=="V0" and mask_path else None,
                    "archived_delivery_time_scope":"offline nominal schedule only",
                    "actual_online_delivery_measured":False,"offline_combined_scenario_processing_elapsed_s":elapsed}
                stream.write(json.dumps({**record,**annotation},ensure_ascii=False,allow_nan=False)+"\n")
    need(files.reads==files.paths and files.denied==1 and refusal_verified,"Worker violated input file contract")
    dump(root/"predictions"/(trial+"_isolation.json"),{
        "trial":trial,"whitelisted_asset_count":len(files.paths),"assets_actually_read":len(files.reads),
        "non_observation_open_refused_in_diagnostic":True,"other_non_observation_opens":files.denied-1,
        "supervision_assets_consulted":0,"regular_input_rows":len(source),"event_only_rows_ingested":0,
        "wall_compute_s":time.perf_counter()-start,
        "python":sys.version.split()[0],"numpy":np.__version__,"opencv":cv2.__version__,"opencv_threads":cv2.getNumThreads()})


def prepare(root):
    protocol=read(root/"configs/tracking_experiments.json")
    config=read(root/"configs/tracking_frozen.json")
    need(config["visual_age_limit_s"]==protocol["baseline_visual_diagnostic_age_s"] and
         config["depth_valid_ratio_min"]==protocol["original_detector_region_depth_threshold"],
         "Tracking changed the inherited diagnostic age or depth prior")
    index_paths=[f'datasets/derived/tracker_approved_index/{t["trial"]}.jsonl' for t in protocol["trials"]]
    hashes={p:sha(root/p) for p in ["configs/tracking_experiments.json","configs/tracking_frozen.json",
                                  "scripts/tracking_algorithms.py","scripts/run_tracking.py",*index_paths]}
    receipt=read(root/"audit/P0_input_receipt.json")
    known={r["released"]:r["sha256"] for r in receipt["copied_observation_payloads"]}
    for path in index_paths:
        for f in rows(root/path):
            for k in ("rgb","depth","support_mask","prediction_mask"):
                asset=f[k]
                if asset and (k!="prediction_mask" or f["accepted_detector_anchor"]):
                    if asset not in hashes:
                        value=sha(approved_file(root,asset))
                        need(value==known[asset],"Approved input file differs after P0")
                        hashes[asset]=value
    dump(root/"audit/pre_run_tracking_freeze.json",{"frozen_utc":now(),"files_sha256":hashes,"supervision_inputs_in_manifest":False,
        "method_count":3,"new_tracker_count":2,"scheduling":"one offline worker per source, sequential; OpenCV 1 thread",
        "claim_scope":"same current and past regular archived RGB-D only"})


def run(root):
    p=root/"audit/pre_run_tracking_freeze.json"
    need(p.is_file(),"Freeze the measurement protocol before the first reading")
    freeze=read(p)
    for name,digest in freeze["files_sha256"].items():
        need(sha(root/name)==digest,"Frozen tracker or input changed: "+name)
    plan=read(root/"configs/tracking_experiments.json")
    env={**os.environ,"PYTHONDONTWRITEBYTECODE":"1","OMP_NUM_THREADS":"1","OPENBLAS_NUM_THREADS":"1"}
    for entry in plan["trials"]:
        trial=entry["trial"]
        print("Following only regular archived exposures in",trial,flush=True)
        subprocess.run([sys.executable,"-B",str(root/"scripts/run_tracking.py"),"--root",str(root),
                        "--worker",trial],check=True,env=env,cwd=root)
    files={str(p.relative_to(root)):sha(p) for p in sorted((root/"predictions").rglob("*")) if p.is_file()}
    dump(root/"audit/prediction_seal.json",{
        "files_sha256":files,"trials":[x["trial"] for x in plan["trials"]],"pre_evaluation":True,
        "sealed_utc":now(),"run_protocol_sha256":sha(root/"configs/tracking_experiments.json"),
        "execution_freeze_sha256":sha(p),"all_prediction_writers_exited":True,
        "visual_update_measured_in_online_robot":False,"new_mj_steps":0,"new_detector_calls":0})
    print("Prediction seal verified files",len(files))


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,required=True)
    g=ap.add_mutually_exclusive_group()
    g.add_argument("--freeze",action="store_true")
    g.add_argument("--worker")
    args=ap.parse_args()
    root=args.root.resolve(strict=True)
    if args.worker:
        worker(root,args.worker)
    elif args.freeze:
        prepare(root)
    else:
        run(root)
