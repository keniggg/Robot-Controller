"""Hash branch products before opening independent labels, and compare A to the archived worker."""
import csv
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
PARENT=Path(json.loads((ROOT/"configs/active_schedule.json").read_text())["parent"])
VIS=PARENT/"raw/contact_attempt_001/vision"
def rows(path):
    with path.open() as f:
        return [json.loads(l) for l in f]
def digest(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(1048576),b""):
            h.update(b)
    return h.hexdigest()
def main():
    assert json.loads((ROOT/"audit/baseline_gate.json").read_text())
    archives={(r["frame_id"],r["method"]):r for r in rows(VIS/"tracking_q1.jsonl")}
    det=rows(VIS/"detections.jsonl")
    preds={n:rows(ROOT/"predictions"/(n+".jsonl")) for n in ("A","B")}
    assert len(det)==len(preds["A"])==len(preds["B"])==1424
    mismatches=[]
    changes=0
    extra=[]
    for f,(a,b) in enumerate(zip(preds["A"],preds["B"])):
        assert a["frame_id"]==b["frame_id"]==f
        assert a["source_step"]==b["source_step"] and a["rgb_sha256"]==b["rgb_sha256"] and a["depth_sha256"]==b["depth_sha256"]
        if b["extra_scheduled"]:
            extra.append(f)
        for t in (a,b):
            assert t["source_step"]<=t["delivery_step"]
            assert t["replay_read_start_ns"]<=t["replay_result_publish_ns"]<=t["replay_receive_ns"]<=t["replay_consume_start_ns"]<=t["replay_consume_end_ns"]
        assert a["accepted_detector_anchor"]==det[f]["accepted_detector_anchor"] and a["scheduled"]==det[f]["scheduled"]
        for method,m in a["methods"].items():
            arc=archives[f,method]
            bm=b["methods"][method]
            for key in ("q1_state","q2_state","q1_reason","q2_reason","m3_update","available_for_use","tracker_valid","m3_added_pixels","current_tracker_evidence","evidence_kind"):
                if arc[key]!=m[key]:
                    mismatches.append([f,method,key])
            for key,raw in (("m0_sha256_npy","base_mask"),("m3_sha256_npy","m3_mask")):
                orig=arc[raw]
                if (orig and orig["sha256"])!=m[key]:
                    mismatches.append([f,method,key])
            if any(bm[k]!=m[k] for k in ("m0_sha256_npy","m3_sha256_npy","available_for_use","q1_state","q2_state","m3_update")):
                changes+=1
    assert len(extra)<=1
    dirs=("predictions","anchor_events","raw_replay","tracking","quality_gates","region_recovery")
    selection=[]
    for directory in dirs:
        for p in (ROOT/directory).rglob("*"):
            if p.is_file() and not p.is_symlink() and not set(p.parts)&{"__pycache__",".cache","cache","mpl","ultralytics","runtime"}:
                selection.append(p)
    for p in ROOT.glob("configs/*"):
        if p.is_file():
            selection.append(p)
    selection+=list((ROOT/"source_snapshot").glob("replay*.py"))
    with (ROOT/"audit/paired_prediction_hashes.csv").open("x",encoding="utf-8",newline="") as f:
        w=csv.writer(f)
        w.writerow(["path","bytes","sha256"])
        for p in sorted(set(selection)):
            w.writerow([p.relative_to(ROOT).as_posix(),p.stat().st_size,digest(p)])
    seal=dict(status="PAIR_SEALED",utc=datetime.now(timezone.utc).isoformat(),physical_sources=1,exposures=1424,
              inputs_only="RGB-D, camera, planned phase, archived detector messages", extra_frame_ids=extra,
              a_parent_scientific_mismatches=len(mismatches),mismatches_first_25=mismatches[:25],
              paired_changed_method_exposures=changes, inventory_sha256=digest(ROOT/"audit/paired_prediction_hashes.csv"),
              inventory_files=len(set(selection)),independent_full_and_prefix={})
    for n in ("A","B","A_prefix","B_prefix"):
        seal["independent_full_and_prefix"][n]=json.loads((ROOT/"raw_replay"/n/"receipt.json").read_text())
        assert seal["independent_full_and_prefix"][n]["status"]=="PASS"
    with (ROOT/"audit/paired_prediction_seal.json").open("x") as out:
        json.dump(seal,out,ensure_ascii=False,indent=2)
    print(seal["status"],len(mismatches),extra,changes)
if __name__=="__main__":
    main()
