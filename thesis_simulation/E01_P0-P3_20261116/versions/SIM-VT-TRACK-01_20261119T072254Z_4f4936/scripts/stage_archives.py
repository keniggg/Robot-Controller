"""Freeze sensor provenance and select chronologically legal exposures for offline tracking."""
import argparse
from datetime import datetime, timezone
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

THESIS=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
VER=THESIS/"versions"
VERSIONS={
    "VT":VER/"SIM-E03-B-VT-01_20261119T024013Z_06829a",
    "COOBS":VER/"SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301",
    "ROI":VER/"SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62",
    "PRIOR":VER/"SIM-E03-B-VT-01-PRIOR_20261119T042925Z_5343bf",
    "JAW":VER/"SIM-E03-B-VT-01-JAW-GEOM_20261119T070250Z_a1ac89",
    "E02B":VER/"SIM-E02-B_20261118T082354Z_1ba6ab",
    "E01":VER/"SIM-E01-01_20261118T043732Z_87707d",
}
TRIALS={"view_contact_01":"main_contact","view_a_01":"positive_initialization_control",
        "view_clip_01":"negative_stress_fov_control"}
DT=.002
WHITE=("frame_id","source_step","source_time_s","delivery_step","delivery_time_s","camera_pose","camera_intrinsics",
       "prediction_valid","detection_scheduled","regular_sample","rgbd_available","bbox_xywh","confidence",
       "predicted_support_depth_valid_ratio","rgb","depth","support_mask","prediction_mask",
       "delivery_scope","native_camera","ingest_allowed","archive_event_only","nominal_detection_status","accepted_detector_anchor")


def need(ok,msg):
    if not ok:
        raise RuntimeError(msg)


def now():
    return datetime.now(timezone.utc).isoformat()


def sha(p):
    h=hashlib.sha256()
    with Path(p).open("rb") as f:
        for b in iter(lambda:f.read(1<<20),b""):
            h.update(b)
    return h.hexdigest()


def read(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def rows(p):
    with Path(p).open(encoding="utf-8") as f:
        for l in f:
            if l.strip(): yield json.loads(l)


def dump(p,x):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open("x",encoding="utf-8") as f:
        json.dump(x,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def jsonl(p,x):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open("x",encoding="utf-8") as f:
        for r in x: f.write(json.dumps(r,ensure_ascii=False,allow_nan=False)+"\n")


def clock(step,t):
    return type(step) is int and isinstance(t,(float,int)) and math.isfinite(t) and abs(step*DT-t)<5e-9


def ss(step):
    return round(step*DT,9)


class Frozen:
    def __init__(self):
        self.sums={}
        self.used={}

    def bind(self,key,path):
        root=VERSIONS[key]
        p=(root/path).resolve(strict=True)
        rel=p.relative_to(root).as_posix()
        if key not in self.sums:
            self.sums[key]=dict(l.split("  ",1)[::-1] for l in (root/"SHA256SUMS").read_text(encoding="utf-8").splitlines())
        if str(p) not in self.used:
            digest=sha(p)
            need(self.sums[key][rel]==digest,"Archive hash mismatch: "+str(p))
            self.used[str(p)]=digest
        return p,self.used[str(p)]


def mount(root):
    need(root.parent==VER and root.name.startswith("SIM-VT-TRACK-01_"),"Need an isolated SSD release")
    data=subprocess.check_output(["findmnt","-J","-T",str(VER),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"])
    m,=json.loads(data)["filesystems"]
    need(m["target"]=="/home/zhuyupei/ssd_data" and m["uuid"]=="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
         and m["fstype"]=="ext4" and "rw" in m["options"].split(","),"Verify writable SSD identity")
    return m


def protected():
    return {str(f):sha(f) for d in VERSIONS.values() for f in
            (d/"SHA256SUMS",*sorted(d.glob("*manifest.json"))) if f.is_file()}


def same_source(frame,raw,pred,release):
    step=frame["source_step"]
    need(step==raw["physics_step"]==release["physics_step"]==release["visual_source_step"],"Image/state exposure alignment differs")
    need(frame["delivery_step"]==release["visual_delivery_step"] and step<=frame["delivery_step"],"Vision release differs")
    need(clock(step,frame["source_time_s"]) and clock(step,raw["timestamp_sim"]) and
         clock(step,pred["timestamp_sim"]) and clock(frame["delivery_step"],frame["delivery_time_s"]),"Frame clocks differ")
    need(frame["frame_id"]==raw["frame_id"]==pred["frame_id"]==release["frame_id"],"Frame IDs differ")
    need(frame["regular_sample"]==raw["regular_sample"]==pred["regular_sample"]==release["regular_sample"],"Frame acquisition kind differs")
    vision=raw["camera_intrinsics"]
    fields=("fx","fy","cx","cy","width","height","depth_unit")
    need({k:vision[k] for k in fields}==frame["camera_intrinsics"]==
         release["sensor_observation"]["visual_observation"]["camera_intrinsics"],"Effective rendered intrinsics differ")
    pose=frame["camera_pose"]
    original=raw["camera_pose"]
    need(pose["position_m"]==original["position_m"] and pose["R_world_from_optical"]==original["rotation_to_base_optical"],
         "Camera world-optical transform mismatch")
    need(frame["detection_scheduled"]==pred["prediction_scheduled"] and
         frame["detection_status"]==pred["detection_status"],"Detector evidence differs")
    need(not (not frame["regular_sample"] and frame["detection_scheduled"]),"Event-only frame originally scheduled")


def stage(root,continue_empty=False):
    m=mount(root)
    need(shutil.disk_usage(VER).free>3*1024**3,"Insufficient SSD space")
    if continue_empty:
        expected={"audit/storage.json","audit/input_manifest_protection.json","configs/tracking_experiments.json"}
        need({p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}==expected,
             "P0 retry expected an otherwise empty isolated release")
        need(read(root/"audit/storage.json")==m and read(root/"audit/input_manifest_protection.json")==protected(),
             "Scope/protection changed since initial P0")
    else:
        root.mkdir(exist_ok=False)
    for name in ("configs","scripts","datasets/derived","predictions","evaluation","audit","reports","logs",
                 "figures/thesis_png","figures/thesis_pdf","figures/numerical_sources"):
        (root/name).mkdir(parents=True,exist_ok=True)
    if not continue_empty:
        dump(root/"audit/storage.json",m)
        dump(root/"audit/input_manifest_protection.json",protected())
    frozen=Frozen()
    cfg=read(frozen.bind("VT","configs/diagnostic_protocol.json")[0])
    need(cfg["visual_time_age_candidate_s"]==.20 and cfg["tactile_age_s"]==.04 and
         cfg["positive_visual_depth_score_candidate"]==.50,"Unexpected original diagnostic settings")
    other={"COOBS":"results/coobservation_status.json","ROI":"results/roi_summary.json",
           "PRIOR":"results/prior_coverage_summary.json","JAW":"carton_jaw_geometry_audit.json"}
    prior={k:read(frozen.bind(k,p)[0]) for k,p in other.items()}
    need(prior["COOBS"]["status"]=="BLOCKED_AT_GATE_1" and prior["ROI"]["B_contact_qualified"]==0 and
         prior["PRIOR"]["contact_decisions_with_diagnostic_eligible_prior"]==0 and
         prior["JAW"]["conclusion"]=="仍缺依据","Unexpected archived status")
    frozen.bind("VT","reports/SIM-E03-B-VT-01_视触觉同步数据验收报告.md")
    frozen.bind("E01","scripts/run_perception.py")
    reg_path=frozen.bind("VT","datasets/source_group_registry.csv")[0]
    with reg_path.open(encoding="utf-8",newline="") as handle:
        reg={r["source_id"]:r for r in csv.DictReader(handle) if r["condition"]=="nominal"}
    trials=[{"trial":trial,"source_id":"E02B__"+trial,"source_group":reg["E02B__"+trial]["source_group"],"role":role,
             "archive_observation_path":reg["E02B__"+trial]["observation_path"]} for trial,role in TRIALS.items()]
    need(len({r["source_group"] for r in trials})==3,"Duplicate physical source")
    protocol={"scope":"offline nominal archive causality, three preselected source groups",
              "frozen_utc":now(),"trials":trials,"archive_paths":{k:str(v) for k,v in VERSIONS.items()},
              "selection_basis":{
                  "view_contact_01":"specified primary physical contact series and 6.000 s last accepted prediction",
                  "view_a_01":"first listed accepted early wrist-init source of two similarly documented observation sources",
                  "view_clip_01":"historically predeclared FOV truncation stress source with actual accepted starting masks"},
              "selection_used_new_tracking_or_supervision":False,
              "failure_in_stress_control_not_enforced":True,
              "exposure_policy":"unique regular frames only, original source <= archived nominal delivery, event renders excluded",
              "dt_s":DT,"decision_dt_s":.01,"baseline_visual_diagnostic_age_s":.20,"tactile_diagnostic_age_s":.040,
              "original_detector_region_depth_threshold":.50,"offline_mask_iou_diagnostic_min":.50,
              "offline_iou_threshold_basis":"inherits sealed E02-B post-audit target-match convention; never used online",
              "allow_only_accepted_regular_detector_initialization_and_reinitialization":True,
              "actual_online_inference_handoff_observed":False,
              "new_mj_steps":0,"dynamic_trials":0,"detector_calls":0,"formal_m0_m6":"HOLD"}
    if continue_empty:
        archived=read(root/"configs/tracking_experiments.json")
        protocol["frozen_utc"]=archived["frozen_utc"]
        need(protocol==archived,"Initial P0 selection or protocol differs")
    else:
        dump(root/"configs/tracking_experiments.json",protocol)
    p0={}
    assets=[]
    rawdir=Path("datasets/SIM_E02_B")
    for entry in trials:
        n=entry["trial"]
        aid=Path(entry["archive_observation_path"])
        phys=Path("datasets/supervision/per_source")/entry["source_id"]
        replay=list(rows(frozen.bind("VT",aid/"visual_events.jsonl")[0]))
        idx=list(rows(frozen.bind("E02B",rawdir/"annotations"/n/"frames.jsonl")[0]))
        pred=list(rows(frozen.bind("E02B",rawdir/"yolo_predictions"/n/"predictions.jsonl")[0]))
        nominal=list(rows(frozen.bind("E02B",rawdir/"sensor_observation/nominal"/n/"camera_aligned.jsonl")[0]))
        seal=read(frozen.bind("E02B",rawdir/"yolo_predictions"/n/"observation_seal.json")[0])
        need(seal["prediction_before_GT_array_reads"] and len(idx)==len(replay)==len(pred)==len(nominal),"Missing original RGB-D or detector ledger")
        need(seal["detector"]["parameters"]["conf"]==.50 and seal["detector"]["parameters"]["iou"]==.45 and
             seal["detector"]["parameters"]["imgsz"]==640,"Frozen detector parameters differ")
        det=seal["detector"]
        for role in ("weight","wrapper"):
            f=det[role+"_path"]
            d=sha(f)
            need(d==det[role+"_sha256"],"Frozen detector weights or wrapper changed")
            frozen.used[f]=d
        tables=[]
        p0_subset=[]
        for frame,raw,prediction,release in zip(replay,idx,pred,nominal):
            same_source(frame,raw,prediction,release)
            rec={k:frame[k] for k in WHITE if k in frame}
            key=frame["frame_id"]
            room=root/"datasets/derived/input_assets"/n/f"{key:06d}"
            room.mkdir(parents=True)
            for field,origin_name,fn in (("rgb","rgb_path","rgb.png"),("depth","depth_path","depth.npy"),
                                         ("support_mask","depth_support_mask","support.npy"),
                                         ("prediction_mask","predicted_mask","accepted_detector_mask.npy")):
                if frame[field] is None:
                    continue
                sealed_path,digest=frozen.bind("VT",frame[field])
                raw_fp=(prediction if field=="prediction_mask" else raw)[origin_name]
                original,original_sha=frozen.bind("E02B",raw_fp)
                need(digest==original_sha and (field!="prediction_mask" or original_sha==prediction["predicted_mask_sha256"]),
                     "RGB-D/support/frozen mask differs across source archives")
                # Event assets are retained for explanation only. The strict tracker
                # whitelist receives a separate regular-exposure ledger.
                dst=room/fn
                shutil.copyfile(sealed_path,dst)
                need(sha(dst)==digest,"Copied sensor asset differs")
                rec[field]=dst.relative_to(root).as_posix()
                assets.append({"trial":n,"frame_id":key,"field":field,"archive_source":str(original),
                               "vt_alias":str(sealed_path),"released":rec[field],"sha256":digest})
            rec.update({"ingest_allowed":bool(frame["regular_sample"]),
                        "archive_event_only":not frame["regular_sample"],"nominal_detection_status":frame["detection_status"],
                        "accepted_detector_anchor":bool(frame["regular_sample"] and frame["detection_scheduled"] and
                            frame["prediction_valid"] and frame["prediction_mask"] is not None and frame["rgbd_available"] and
                            (frame["predicted_support_depth_valid_ratio"] or 0)>=.50)})
            need(rec["delivery_scope"]=="archived_nominal_offline_release_schedule" and
                 frame["real_online_inference_delivery_time_s"] is None,"Archived experiment has a different timing scope")
            p0_subset.append({**rec,"source_trial":n,"source_group":entry["source_group"],
                              "physical_state_sample_utc_archive":raw["timestamp_wall"],"offline_render_utc_archive":raw["render_timestamp_wall"],
                              "actual_online_prediction_delivery_ns":None})
            if rec["ingest_allowed"]:
                tables.append(rec)
        legal=[r["frame_id"] for r in tables]
        steps=[r["source_step"] for r in tables]
        need(len(legal)==len(set(legal)) and all(a<b for a,b in zip(steps,steps[1:])),"Duplicate or unsorted regular exposures")
        jsonl(root/"datasets/derived/observation_index"/f"{n}.jsonl",p0_subset)
        jsonl(root/"datasets/derived/tracker_approved_index"/f"{n}.jsonl",tables)
        labels=list(rows(frozen.bind("VT",phys/"physics_labels.jsonl")[0]))
        geo={r["frame_id"]:r for r in rows(frozen.bind("VT",phys/"geometry_frames.jsonl")[0])}
        touch=list(rows(frozen.bind("VT",aid/"abstract_deliveries.jsonl")[0]))
        contact=next((r for r in labels if r["label_valid"] and r["contact_label"]!="no_contact"),None)
        first_touch=next((r for r in touch if r["valid_left"] and r["valid_right"] and
                          ss(r["delivery_step"]-r["source_step"])<=.040 and max(r["left"],r["right"])>0),None)
        accepted=[r for r in tables if r["accepted_detector_anchor"]]
        p0[n]={"all_archived_frames":len(replay),"regular_ingested":len(tables),"excluded_event_frames":len(replay)-len(tables),
               "accepted_detector_anchor_count":len(accepted),"first_anchor_frame_id":accepted[0]["frame_id"] if accepted else None,
               "last_anchor_frame_id":accepted[-1]["frame_id"] if accepted else None,
               "last_anchor_time_s":ss(accepted[-1]["source_step"]) if accepted else None,
               "first_physical_contact_s":ss(contact["step"]) if contact else None,
               "first_nonzero_tactile_delivery_s":ss(first_touch["delivery_step"]) if first_touch else None,
               "offline_fov_truncated_capture_count":sum(bool(g["fov_truncated"]) for g in geo.values()),
               "raw_inference_provenance":{"weight_sha256":det["weight_sha256"],"wrapper_sha256":det["wrapper_sha256"],"parameters":det["parameters"]}}
        if n=="view_contact_01":
            proof={k:next(r for r in p0_subset if r["source_step"]==step) for k,step in
                   [("first_contact_event",4961),("neighbor_regular_after_first_touch",4967),("ten_seconds",5000)]}
            miss=proof["ten_seconds"]
            need(not proof["first_contact_event"]["ingest_allowed"] and proof["neighbor_regular_after_first_touch"]["ingest_allowed"]
                 and miss["detection_scheduled"] and miss["nominal_detection_status"]=="no_detection" and geo[miss["frame_id"]]["visible_px"]>0,
                 "Expected event-vs-exposure or 10s historical miss differs")
            need(tuple(p0[n][k] for k in ("last_anchor_time_s","first_physical_contact_s","first_nonzero_tactile_delivery_s"))==(6.,9.922,9.93),
                 "Unexpected main archival chronology")
            p0[n]["anchor_checks"]={k:{"frame_id":v["frame_id"],"source_step":v["source_step"],
              "source_time_s":ss(v["source_step"]),"ingest_allowed":v["ingest_allowed"],
              "detector_status":v["nominal_detection_status"],"offline_visible_px":geo[v["frame_id"]]["visible_px"]}
              for k,v in proof.items()}
    dump(root/"audit/P0_input_receipt.json",{"groups":p0,"geometry_used_only_to_check_archived_report":True,
                                          "original_source_sha256":frozen.used,"copied_observation_payloads":assets})
    print(root)
    print(json.dumps({k:{a:v[a] for a in ("regular_ingested","excluded_event_frames","accepted_detector_anchor_count")} for k,v in p0.items()}))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    p.add_argument("--continue-empty",action="store_true")
    args=p.parse_args()
    stage(args.root,args.continue_empty)
