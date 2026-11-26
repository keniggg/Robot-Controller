"""Draw thesis figures only from archived sensor records and offline evaluation."""
import argparse
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from study_vt import Frozen, SRC, dump, read, read_rows, require, sha

NOM = "datasets/observations/E02B__view_contact_01__nominal/"
SUP = "datasets/supervision/per_source/E02B__view_contact_01/"
DELAY = "datasets/observations/E02B__view_contact_01__assumed_rgbd_delay/"
DROP = "datasets/observations/E02B__view_contact_01__drop_burst/"
HOLE = "datasets/observations/E02B__view_contact_01__assumed_local_depth_missing/"
BLUE = "#15628c"
GREEN = "#19755a"
ORANGE = "#bb562c"
GRAY = "#66717d"


def show(root, ax, image, caption, prediction=None):
    ax.imshow(plt.imread(root / image))
    if prediction:
        array = np.load(root / prediction, allow_pickle=False)
        ax.contour(array, [.50], colors="#ffcb4f", linewidths=1)
    ax.set_title(caption, fontsize=9, loc="left")
    ax.axis("off")


def save_archive(root, source, destination, frozen):
    evidence = frozen.confirm(source)
    out = root / destination
    out.parent.mkdir(parents=True, exist_ok=True)
    with source.open("rb") as src, out.open("xb") as dst:
        shutil.copyfileobj(src, dst)
    require(sha(out) == evidence["sha256"], "Media changed on copy")
    return {"copy": destination, **evidence}


def plot(root):
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "savefig.bbox": "tight"})
    manifest = []
    def export(fig, identity, what, numeric, sources):
        p = f"figures/numeric/{identity}.json"
        dump(root / p, numeric)
        artifacts = []
        for ext in ("png", "pdf"):
            path = f"figures/thesis_{ext}/{identity}.{ext}"
            require(not (root / path).exists(), "Figure output already exists")
            fig.savefig(root / path, dpi=300, facecolor="white")
            artifacts.append({"path": path, "sha256": sha(root / path)})
        plt.close(fig)
        files = [p, "scripts/figures_vt.py", "configs/diagnostic_protocol.json", *sources]
        manifest.append({"id": identity, "scope": what,
                         "dependencies": [{"path": str(f), "sha256": sha(root / f)} for f in files],
                         "artifacts": artifacts})

    named = read(root / "results/pair_summary.json")
    nominal = [s for s in named if s["cohort"] == "E02B_CARTON_REAL_001_PROXY" and s["condition"] == "nominal"]
    trial = next(s for s in nominal if s["source_id"] == "E02B__view_contact_01")
    contact = trial["first_physical_contact_s"]
    full_frame = list(read_rows(root / (NOM + "visual_events.jsonl")))
    geom = list(read_rows(root / (SUP + "geometry_frames.jsonl")))
    by_frame = {row["frame_id"]: row for row in full_frame}
    tactile = list(read_rows(root / (NOM + "abstract_deliveries.jsonl")))
    decisions = list(read_rows(root / (NOM + "paired_decisions.jsonl")))
    dense = list(read_rows(root / (SUP + "physics_labels.jsonl")))
    events = {"last_positive": round(trial["last_positive_before_first_contact_s"], 3),
              "physical_contact": round(contact, 3),
              "tactile_delivery": round(trial["first_nonzero_tactile_delivery_s"], 3)}
    geom_series = [dict({k: r[k] for k in ("frame_id", "source_time_s", "visible_px", "in_frame_fraction",
                                         "geometry_status", "occluder_pixels")},
                   detection_status=by_frame[r["frame_id"]]["detection_status"],
                   prediction_valid=by_frame[r["frame_id"]]["prediction_valid"])
                   for r in geom]
    fig, ax = plt.subplots(3, 1, figsize=(8, 6), sharex=True, constrained_layout=True)
    t = [g["source_time_s"] for g in geom_series]
    ax[0].plot(t, [g["visible_px"] for g in geom_series], color=BLUE, label="Visible target pixels (offline)")
    ax[0].scatter([g["source_time_s"] for g in geom_series if g["prediction_valid"]],
                  [g["visible_px"] for g in geom_series if g["prediction_valid"]],
                  s=12, color=GREEN, label="Frozen YOLO positive", zorder=2)
    ax[0].set_ylabel("Pixels")
    ax[0].legend(loc="upper left")
    ax[1].plot(t, [g["in_frame_fraction"] for g in geom_series], color=GRAY)
    ax[1].set_ylabel("In-frame fraction")
    ax[1].set_ylim(0, 1.05)
    ax[1].text(.99,.9,"Gap: archived full projection unavailable",transform=ax[1].transAxes,
               ha="right",color=GRAY,fontsize=8)
    for side, color in (("left", BLUE), ("right", ORANGE)):
        ax[2].plot([r["time_s"] for r in dense], [r[side + "_force_n"] for r in dense],
                   color=color, label=side.capitalize())
    ax[2].set_ylabel("Contact force (N)\n(offline only)")
    ax[2].legend(loc="upper left")
    for n, a in enumerate(ax):
        a.axvline(events["last_positive"], color=GREEN, linestyle=":", lw=1,
                  label="Last positive" if n == 0 else None)
        a.axvline(contact, color=ORANGE, linestyle="--", lw=1, label="First contact" if n == 0 else None)
    ax[0].legend(loc="upper left", ncol=2, fontsize=8)
    ax[-1].set_xlabel("MuJoCo simulation time (s)")
    fig.suptitle("Wrist observability and physical contact · view_contact_01")
    export(fig, "F01_contact_observability", "Carton proxy, offline geometry and contact force",
           {"frames": geom_series, "contact_truth": dense, "events_s": events},
           [NOM+"visual_events.jsonl", SUP+"geometry_frames.jsonl", SUP+"physics_labels.jsonl"])

    frame_numeric, coverage_deps = [], []
    for s in nominal:
        fn = s["observation_path"]+"/visual_events.jsonl"
        gn = s["offline_supervision_path"]+"/geometry_frames.jsonl"
        coverage_deps.extend([fn, gn])
        detections = {v["frame_id"]: v for v in read_rows(root / fn)}
        for g in read_rows(root / gn):
            v = detections[g["frame_id"]]
            frame_numeric.append({"source_id": s["source_id"], "frame_id": v["frame_id"],
                "geometry_visible": g["visible_px"] > 0, "fov_truncated": g["fov_truncated"],
                "geometry_depth": g["target_depth_valid_ratio"], "scheduled": v["detection_scheduled"],
                "detected": v["prediction_valid"], "raw_rgbd": v["rgbd_available"],
                "depth_under_prediction": v["predicted_support_depth_valid_ratio"], "target_agreement": g["prediction_target_agrees"]})
    subsets = [("All archived\nexposures", frame_numeric),
               ("YOLO scheduled", [r for r in frame_numeric if r["scheduled"]]),
               ("YOLO positive", [r for r in frame_numeric if r["detected"]])]
    stages = ["Target visible (offline)", "RGB-D available", "Visible-target depth > 0 (offline)", "YOLO positive",
              "Depth under prediction ≥ 0.50"]
    fig, ax = plt.subplots(figsize=(8, 3.9), constrained_layout=True)
    for i, (title, subset) in enumerate(subsets):
        counts = [sum(r["geometry_visible"] for r in subset), sum(r["raw_rgbd"] for r in subset),
                  sum((r["geometry_depth"] or 0) > 0 for r in subset), sum(r["detected"] for r in subset),
                  sum((r["depth_under_prediction"] or 0) >= .5 for r in subset)]
        denominator = len(subset)
        ax.barh(np.arange(5) + (i-1)*.23, [c / denominator for c in counts], height=.21,
                label=f"{title.replace(chr(10),' ')} (n={denominator})", color=[BLUE,GREEN,ORANGE][i])
    ax.set_xlim(0,1.025)
    ax.set_yticks(range(5), stages)
    ax.invert_yaxis()
    ax.set_xlabel("Fraction within each group of exposures")
    ax.legend(loc="lower center", bbox_to_anchor=(.50,1.01), ncol=3, fontsize=8)
    export(fig, "F02_visibility_detection_depth", "Simulated sensor and offline scene geometry on separate axes",
           frame_numeric, coverage_deps)

    low, high = 5.72, 6.24
    nominal_near = [r for r in full_frame if low <= r["source_time_s"] <= high and r["regular_sample"]]
    delayed_near = [r for r in read_rows(root / (DELAY+"visual_events.jsonl"))
                    if low <= r["source_time_s"] <= high and r["delivery_time_s"] <= high]
    touch_near = [r for r in tactile if low <= r["source_time_s"] <= high]
    ticks = [r["decision_time_s"] for r in decisions if low <= r["decision_time_s"] <= high]
    fig, ax = plt.subplots(figsize=(8, 3.5), constrained_layout=True)
    ax.scatter([r["source_time_s"] for r in nominal_near], [3]*len(nominal_near), color=BLUE, zorder=3)
    for v in delayed_near:
        ax.annotate("", xy=(v["delivery_time_s"],2), xytext=(v["source_time_s"],2),
                    arrowprops={"arrowstyle":"->","color":ORANGE,"lw":1})
        ax.scatter(v["source_time_s"],2, color=ORANGE, s=12)
    ax.vlines([r["source_time_s"] for r in touch_near], .86, 1.14, color=GREEN, lw=.8)
    ax.vlines(ticks, -.14,.14, color=GRAY, lw=.8)
    ax.set_xlim(low,high)
    ax.set_ylim(-.35,3.4)
    ax.set_yticks(range(4),["Decision replay 100 Hz","Synthetic tactile 100 Hz","Camera +60 ms assumed","Native camera 15 Hz"])
    ax.set_xlabel("MuJoCo simulation time (s)")
    ax.set_title("Asynchronous sampling and declared releases · view_contact_01")
    export(fig, "F03_sampling_delivery_timeline", "Archive exposures and diagnostic releases; YOLO online latency unobserved",
           {"camera_nominal":nominal_near,"camera_delayed":delayed_near,"tactile_observations":touch_near,"decision_grid":ticks},
           [NOM+"visual_events.jsonl", DELAY+"visual_events.jsonl", NOM+"abstract_deliveries.jsonl", NOM+"paired_decisions.jsonl"])

    notices = [(6., "Pre-contact · detected"),(6.2,"Visible · scheduled miss"),(round(contact,3),"Contact · not scheduled")]
    selected = [(next(v for v in full_frame if abs(v["source_time_s"]-t)<1e-7), title) for t,title in notices]
    frozen = Frozen()
    media_evidence = []
    fig, axes = plt.subplots(1,3,figsize=(10,3), constrained_layout=True)
    sampled_media = []
    for ax, (v, title) in zip(axes,selected):
        show(root,ax,v["rgb"], f'{v["source_time_s"]:.3f} s · {title}', v["prediction_mask"])
        sampled_media.extend(x for x in (v["rgb"],v["depth"],v["prediction_mask"]) if x)
        name = f'screenshots/view_contact_01_frame_{v["frame_id"]:06d}.png'
        media_evidence.append(save_archive(root, root / v["rgb"], name, frozen))
    export(fig,"F04_wrist_contact_frames","Unmodified wrist RGB with separately drawn frozen prediction contour when available",
           [dict(v, caption=caption) for v,caption in selected],
           [NOM+"visual_events.jsonl",SUP+"geometry_frames.jsonl",*sampled_media])

    fig, axes = plt.subplots(3,1,figsize=(8,6),sharex=True,constrained_layout=True)
    mt = [r["decision_time_s"] for r in decisions]
    for field,color,label in [("confidence",BLUE,"Prediction confidence"),("mask_depth_valid_ratio",GREEN,"Mask depth fraction")]:
        axes[0].plot(mt,[r["vision"][field] if r["vision"][field] is not None else np.nan for r in decisions],
                     color=color,label=label)
    axes[0].legend(loc="lower left")
    for field,color,label in [("age_s",BLUE,"Latest frame age"),("history_age_s",ORANGE,"Last positive age")]:
        axes[1].plot(mt,[r["vision"][field] if r["vision"][field] is not None else np.nan for r in decisions],color=color,label=label)
    axes[1].axhline(.20,color=GRAY,ls=":",label="0.20 s diagnostic prior")
    axes[1].set_ylabel("Age (s)")
    axes[1].legend(loc="upper left")
    drop = list(read_rows(root / (DROP+"paired_decisions.jsonl")))
    axes[2].plot(mt,[r["tactile"]["right"] for r in decisions],color=ORANGE,label="Right synthetic response")
    axes[2].plot(mt,[r["tactile"]["left"] for r in decisions],color=GREEN,label="Left synthetic response")
    axes[2].fill_between([r["decision_time_s"] for r in drop],0,1,where=[not r["tactile"]["both_valid"] for r in drop],
                         transform=axes[2].get_xaxis_transform(),color=GRAY,alpha=.18,label="Tactile unavailable in drop branch")
    axes[2].set_ylabel("Relative response")
    axes[2].set_xlabel("MuJoCo simulation time (s)")
    axes[2].legend(loc="upper left",fontsize=8)
    for a in axes:
        a.axvline(contact,color=GRAY,ls="--",lw=1)
    export(fig,"F05_quality_time_series","Components of diagnostic quality vector and archived drop-burst sensitivity",
           {"nominal":decisions,"drop_burst_tactile":[{"time_s":r["decision_time_s"],**r["tactile"]} for r in drop],"events_s":events},
           [NOM+"paired_decisions.jsonl",DROP+"paired_decisions.jsonl"])

    joint = read(root / "results/aggregate_coverage.json")
    cells = joint["coverage_by_cohort"]["nominal"]
    labels = ["no_contact","left_only_contact","right_only_contact","bilateral_contact"]
    states = ["visual_valid_touch_valid","visual_valid_touch_unavailable","visual_unavailable_touch_valid","both_unavailable"]
    z = np.array([[cells[s+"__"+l]["decision_span_s"] for l in labels] for s in states])
    fig,ax = plt.subplots(figsize=(8,4.1),constrained_layout=True)
    im=ax.imshow(z,cmap="Blues",aspect="auto")
    for (i,j), v in np.ndenumerate(z):
        ax.text(j,i,f"{v:.2f}",ha="center",va="center",color="white" if v>z.max()*.55 else "#17212b")
    ax.set_xticks(range(4), ["No contact","Left only","Right only","Bilateral"])
    ax.set_yticks(range(4), ["Visual valid / tactile valid","Visual valid / tactile unavailable",
                             "Visual unavailable / tactile valid","Both unavailable"])
    ax.set_title("Joint coverage of 11 nominal physical source groups")
    ax.set_xlabel("Offline contact label")
    fig.colorbar(im,ax=ax,label="Decision interval coverage (s)")
    export(fig,"F06_joint_validity_coverage","Nominal carton archive only; no same-source fault variants pooled",
           cells,["results/coverage_rows.csv","results/aggregate_coverage.json"])

    real_rgb = SRC["CARTON01"] / "datasets/carton_real/B_20261024T021643Z_9c020ce9/000000/rgb.png"
    real_annotation = SRC["CARTON03"] / "annotations/round_01/B_000000.json"
    old = next(read_rows(root/"datasets/observations/REUSE__fixed_close/visual_events.jsonl"))
    comparison = []
    real_media = "screenshots/real_carton_B_000000.png"
    media_evidence.append(save_archive(root,real_rgb,real_media,frozen))
    name = "screenshots/r27_reuse_frame_000000.jpg"
    media_evidence.append(save_archive(root, root / old["rgb"], name, frozen))
    fig, axes = plt.subplots(1,3,figsize=(10,3),constrained_layout=True)
    positive = selected[0][0]
    show(root,axes[0],positive["rgb"],"Proxy · YOLO positive",positive["prediction_mask"])
    show(root,axes[1],real_media,"Real D405 B · YOLO miss")
    if real_annotation.is_file():
        for shape in read(real_annotation)["shapes"]:
            if shape["label"]=="carton_visible":
                p=np.array(shape["points"]+shape["points"][:1])
                axes[1].plot(p[:,0],p[:,1],color="#ffcb4f",lw=1)
        comparison.append(frozen.confirm(real_annotation))
    show(root,axes[2],old["rgb"],"r27 box · outside wrist FOV")
    export(fig,"F07_heterogeneous_failure_examples","Separate physical sources; left prediction outline, center offline polygon",
           {"proxy":{"rgb":positive["rgb"],"prediction":positive["prediction_mask"]},
            "real_B":{"rgb":real_media,"offline_annotations":comparison},
            "r27":{"rgb":old["rgb"],"raw_depth":old["depth"],"status":old["detection_status"]}},
           [positive["rgb"],positive["prediction_mask"],real_media,old["rgb"],old["depth"],
            "results/r27_wrist_camera_summary.json",*([real_annotation] if real_annotation.is_file() else [])])

    for f in ("view_contact_01_frozen_vision_preview.mp4","view_contact_01_preview_timestamps.csv",
              "view_contact_01_preview_manifest.json"):
        media_evidence.append(save_archive(root, SRC["E02B"]/"videos/SIM_E02_B"/f,"videos/"+f,frozen))
    dump(root / "figure_manifest.json", {"schema": 1,"figures":manifest,"copied_media":media_evidence})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    plot(parser.parse_args().root)
