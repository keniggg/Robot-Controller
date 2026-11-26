"""Independently check released timing and summarize held-out physical source coverage."""
import argparse
from collections import defaultdict
from pathlib import Path
from statistics import median

from study_vt import dump, read, read_rows, require, sha

MODES = {(True,True): "visual_valid_touch_valid", (True,False): "visual_valid_touch_unavailable",
         (False,True): "visual_unavailable_touch_valid", (False,False): "both_unavailable"}
LABELS = ("no_contact","left_only_contact","right_only_contact","bilateral_contact")


def check_causal(rows, visual, tactile, cfg):
    camera = [v for v in visual if v["delivery_step"] is not None]
    positive = [v for v in camera if v["prediction_valid"]]
    streams = (camera,positive,tactile)
    offsets = [0,0,0]
    forbidden = ("object_pose", "object_pose_gt", "visible_px", "occluder_pixels", "left_force_n", "right_force_n",
                 "contact_label", "fov_truncated", "visible_mask", "target_prediction_agrees", "projected_inframe_px")
    for row in rows:
        now, vis, touch = row["decision_step"],row["vision"],row["tactile"]
        require(not set(forbidden).intersection(row.keys() | vis.keys() | touch.keys()), "Offline labels entered learner data")
        require(now % 5 == 0, "Decision off 100 Hz grid")
        keys = ((vis["source_step"],vis["delivery_step"]), (vis["history_source_step"],vis["history_delivery_step"]),
                (touch["source_step"],touch["delivery_step"]))
        for n, stream in enumerate(streams):
            pos = offsets[n]
            while pos < len(stream) and stream[pos]["delivery_step"] <= now:
                pos += 1
            offsets[n] = pos
            s, d = keys[n]
            if not pos:
                require(s is None and d is None, "Unavailable sample was used")
            else:
                event = stream[pos-1]
                require((s,d) == (event["source_step"],event["delivery_step"]) and s <= d <= now,
                        "Latest causal delivery mismatch")
        for source, age in [(vis["source_step"],vis["age_s"]), (vis["history_source_step"],vis["history_age_s"]),
                            (touch["source_step"],touch["age_s"])]:
            require(source is None and age is None or abs(age-(now-source)*.002)<1e-10,"Wrong source age")
        if vis["current_candidate_valid"]:
            require(vis["prediction_valid"] and vis["rgbd_fresh_candidate"] and
                    vis["age_s"] <= cfg["visual_time_age_candidate_s"] and
                    vis["mask_depth_valid_ratio"] >= cfg["positive_visual_depth_score_candidate"], "Current vision leaked a fallback")
        if touch["both_valid"]:
            require(touch["left"] is not None and touch["right"] is not None and touch["age_s"] <= cfg["tactile_age_s"],
                    "Invalid tactile released")


def new_cell():
    return {"decisions": 0,"span":0., "groups":set(), "camera_refs":set(),"target_refs":set(),
            "tactile_refs":set(),"ages":[], "history_ages":[], "nonzero":0}


def finalize(cell):
    ages = cell["ages"]
    histories = cell["history_ages"]
    return {"decision_records":cell["decisions"], "decision_span_s":round(cell["span"],9),
            "independent_source_groups":len(cell["groups"]), "referenced_camera_exposures":len(cell["camera_refs"]),
            "referenced_target_matched_exposures":len(cell["target_refs"]),
            "valid_tactile_samples":len(cell["tactile_refs"]), "nonzero_tactile_decisions":cell["nonzero"],
            "referenced_visual_age_s":[min(ages),median(ages),max(ages)] if ages else None,
            "history_age_s":[min(histories),median(histories),max(histories)] if histories else None}


def verify(root):
    cfg = read(root / "configs/diagnostic_protocol.json")
    summary = read(root / "results/pair_summary.json")
    bank = {}
    split = read(root / "datasets/split_protocol.json")
    for slices in split["diagnostic_inherited_folds"].values():
        identities = [g for portion in slices.values() for g in portion]
        require(len(identities) == len(set(identities)), "Fold leaks a physical source")
    coverage = defaultdict(lambda:defaultdict(new_cell))
    nominal_actual = defaultdict(lambda: {"dur_s":0., "frames":0, "scheduled_frames":0, "positive_frames":0,
                                           "matched_frames":0,"tactile":0,"groups":set(),"nonzero_delivered":0})
    trial_summaries = {}
    for s in summary:
        sid, group = s["source_id"], s["source_group"]
        require(bank.setdefault(sid,group) == group, "A variant changes the source group")
        obs_dir = root / s["observation_path"]
        rows = list(read_rows(obs_dir/"paired_decisions.jsonl"))
        visual = list(read_rows(obs_dir/"visual_events.jsonl"))
        tactile = list(read_rows(obs_dir/"abstract_deliveries.jsonl"))
        labels = {p["step"]:p for p in read_rows(root/s["offline_supervision_path"]/"physics_labels.jsonl")}
        public=list(read_rows(root/s["physics_path"]))
        require(len(public) == len(labels) == s["physics_records"] and
                all(b["step"] == a["step"]+1 and abs(b["time_s"]-a["time_s"]-.002)<1e-9 for a,b in zip(public,public[1:])),
                "Dense physical record inconsistency")
        g = root / s["offline_supervision_path"] / "geometry_frames.jsonl"
        geometry = {row["frame_id"]:row for row in read_rows(g)} if g.is_file() else {}
        for v in visual:
            require((root/v["rgb"]).is_file() and (root/v["depth"]).is_file(), "Missing paired raw assets")
            if v["prediction_valid"]:
                require(v["detection_scheduled"] and (root/v["prediction_mask"]).is_file(),"Unbound detector positive")
        check_causal(rows,visual,tactile,cfg)
        is_e02 = s["cohort"].startswith("E02B_")
        cohort = s["condition"] if is_e02 else "r27_interface_only"
        acquired = {a["frame_id"]: a for a in visual}
        independent = coverage[cohort]
        for r in rows:
            vision,touch = r["vision"],r["tactile"]
            v,t = vision["current_candidate_valid"],touch["both_valid"]
            label = labels[r["decision_step"]]["contact_label"]
            cell = independent[MODES[v,t]+"__"+label]
            cell["groups"].add(group)
            cell["decisions"] += 1
            cell["span"] += min(.01,(public[-1]["step"]-r["decision_step"])*.002)
            frame = acquired.get(vision["frame_id"])
            if frame:
                cell["camera_refs"].add((sid,frame["frame_id"]))
                geo = geometry.get(frame["frame_id"])
                if geo and geo["prediction_target_agrees"] is True:
                    cell["target_refs"].add((sid,frame["frame_id"]))
                cell["ages"].append(vision["age_s"])
            if vision["history_age_s"] is not None:
                cell["history_ages"].append(vision["history_age_s"])
            if t:
                cell["tactile_refs"].add((sid,touch["source_step"]))
                cell["nonzero"] += int(any(touch[side] > 0 for side in ("left","right")))
        if cohort == "nominal":
            for label, value in s["physical_contact_span_s"].items():
                cell=nominal_actual[label]
                cell["dur_s"] += value
                if value:
                    cell["groups"].add(group)
            for row in visual:
                state = labels[row["source_step"]]["contact_label"]
                cell=nominal_actual[state]
                cell["frames"]+=1
                cell["scheduled_frames"]+=int(row["detection_scheduled"])
                cell["positive_frames"]+=int(row["prediction_valid"])
                cell["matched_frames"]+=int(geometry[row["frame_id"]]["prediction_target_agrees"] is True)
            for row in tactile:
                state=labels[row["source_step"]]["contact_label"]
                cell=nominal_actual[state]
                cell["tactile"]+=int(row["valid_left"] and row["valid_right"])
                cell["nonzero_delivered"]+=int(row["valid_left"] and row["valid_right"] and
                                              any(row[side]>0 for side in ("left","right")))
        trial_summaries[s["name"]]={"decisions_checked":len(rows),"physical_rows_checked":len(public),
                                     "native_frames_linked":len(visual),"tactile_deliveries_linked":len(tactile)}
    result = {"coverage_by_cohort": {name:{status+"__"+label:finalize(cells[status+"__"+label])
               for status in MODES.values() for label in LABELS} for name,cells in coverage.items()},
              "nominal_native_exposure_and_tactile_by_source_contact_label": {label:{
              **cell,"dur_s":round(cell["dur_s"],9),"groups":len(cell["groups"])} for label,cell in nominal_actual.items()},
              "nominal_recoveries": {s["source_id"]:{k:s[k] for k in ("detection_recoveries","physical_contact_loss_regain",
                         "available_abstract_response_loss_regain")} for s in summary if s["condition"]=="nominal"},
              "nominal_group_count":len({s["source_group"] for s in summary if s["condition"] == "nominal"}),
              "cohort_scope":"Only nominal data describe independent carton coverage. Fault branches are paired, not new trials.",
              "verification":trial_summaries}
    dump(root / "results/aggregate_coverage.json",result)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    verify(parser.parse_args().root)
