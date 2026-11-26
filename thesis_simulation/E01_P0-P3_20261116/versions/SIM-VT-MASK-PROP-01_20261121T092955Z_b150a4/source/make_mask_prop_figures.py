"""Rebuild Mask Prop 01 scientific figures from sealed predictions and original pixels."""
import argparse
from collections import defaultdict
import csv
import hashlib
import json
from pathlib import Path
import platform

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
import numpy as np

CONFIG = "configs/mask_prop_figures.json"
SCORES = "results/causal_replay_per_frame.csv"
TRANSITIONS = "results/original_good_bad_transition.csv"
CONTACT = "results/contact_13_frames_comparison.csv"
LOCAL = "results/fixed_transform_local_790_815.csv"
FIXED = "results/fixed_transform_comparison.csv"
CAUSAL = "predictions/causal/CONTACT__nominal/causal_rows.jsonl"
ORIGINAL = "results/diagnosis/pixel_quality_full.csv"
EVENTS = "evidence/events_timeline.json"
SCOPE = "Simulation-derived · offline replay"
EMPTY = {"", "-", "None", "null", "NaN"}
OLD = "#475569"
FIX = "#9A5A12"
NEW = "#007A87"
TRUE = "#078346"
BAD = "#BC3C36"
FP = "#FF6A5A"
FN = "#B28DFF"

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "axes.spines.right": False,
                     "axes.spines.top": False, "axes.labelcolor": "#29374D",
                     "text.color": "#1B2B42", "pdf.fonttype": 42,
                     "savefig.facecolor": "white", "figure.facecolor": "white"})


def js(path):
    return json.loads(path.read_bytes())


def tab(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def sh(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1048576), b""):
            digest.update(chunk)
    return digest.hexdigest()


def ref(path, versions):
    return {"relative_to_versions_root": path.relative_to(versions).as_posix(),
            "sha256": sh(path)}


def checked(directory, p, identity):
    file = (directory / p).resolve(strict=True)
    if directory not in file.parents or sh(file) != identity:
        raise ValueError(f"Archive path or SHA-256 mismatch for {p}")
    return file


def read_mask(directory, meta):
    if meta is None:
        return None
    array = np.load(checked(directory, meta["path"], meta["sha256"]), allow_pickle=False)
    if array.ndim != 2:
        raise ValueError(f'Expected a 2-D mask: {meta["path"]}')
    return array > 0


def read_jsonl(p):
    with p.open(encoding="utf-8") as s:
        return [json.loads(line) for line in s]


def raw_refs(row):
    return {label: {"path": row[path], "sha256": row[identity]}
            for label, path, identity in [
                ("rgb", "rgb_path", "rgb_sha256"), ("depth", "depth_path", "depth_sha256"),
                ("original_mask", "pred_path", "pred_sha256"),
                ("visible_truth", "visible_truth_path", "visible_truth_sha256")]}


def real(v):
    return float(v) if v is not None and v not in EMPTY else np.nan


def arr(rows, key):
    return np.array([real(row[key]) for row in rows])


def yes(v):
    return str(v).lower() in {"1", "true", "yes"}


def grouped(rows):
    result = defaultdict(list)
    for row in rows:
        if row.get("sequence", "CONTACT").upper() != "CONTACT":
            continue
        result[row["method"]].append(row)
    return {m: sorted(result[m], key=lambda r: int(r["frame_id"])) for m in ("V1", "V2")}


def heading(fig, title, detail):
    fig.text(.075, .967, title, fontsize=20, fontweight="bold", va="top")
    fig.text(.076, .924, detail, fontsize=9.1, color="#526277", va="top")


def gate_state(ax, x, fields, labels):
    legend = [
        ("Accepted", "#0D7F83", "s", {"VALID", "ACCEPTED", "ACCEPT"}),
        ("Unknown", "#A97426", "^", {"UNKNOWN", "UNCERTAIN", "PENDING_REACQUIRE"}),
        ("Rejected", "#A5ADB9", "|", {"REJECTED", "REJECT"}),
        ("Unavailable", "#D7DBE2", ".", {"", "MISSING", "UNAVAILABLE", "NO_OBSERVATION", "NO_CANDIDATE", "NONE", "INVALID"})]
    for y, states in enumerate(fields):
        states = [str(s).upper() for s in states]
        categorized = set().union(*(values for _, _, _, values in legend))
        if set(states) - categorized:
            raise ValueError(f"Unexpected quality status: {set(states)-categorized}")
        for _, color, marker, values in legend:
            keep = np.array([s in values for s in states])
            ax.scatter(x[keep], np.full(keep.sum(), y), c=color, marker=marker,
                       s=10 if marker == "|" else 6, linewidths=.48, rasterized=True)
    ax.set_yticks(range(len(labels)), labels)
    ax.invert_yaxis()
    return [Line2D([], [], color=c, marker=m, ls="none", label=l, mew=.7, ms=5)
            for l, c, m, _ in legend]


def timeline(rows, event, orig, causal, config):
    fig, ax = plt.subplots(3, 2, sharex="col", figsize=(12.5, 8.2),
                           gridspec_kw={"height_ratios": [2, 1.25, 1.25]})
    fig.subplots_adjust(left=.075, right=.977, top=.851, bottom=.128, wspace=.27, hspace=.245)
    heading(fig, "Mask accuracy and quality gate decisions",
            f"CONTACT-COOBS-01 · {SCOPE} · fixed-motion V2 includes frozen RGB-D support")
    contact_start = event["first_solver_finger_contact"]["simulation_time_s"]
    source = {}
    for i, (method, seq) in enumerate(grouped(rows).items()):
        assert [int(r["frame_id"]) for r in seq] == list(range(1013))
        t = arr(seq, "source_time_s")
        for field, label, color, style in (("old_iou", "Recursive raster", OLD, "--"),
                                          ("fixed_iou", "Cumulative, motion fixed", FIX, ":"),
                                          ("new_iou", "Cumulative, causal replay", NEW, "-")):
            ax[0,i].plot(t, arr(seq, field), label=label, color=color, ls=style, lw=1.2)
        ax[0,i].set_ylim(0, 1.025)
        ax[0,i].axhline(config["diagnostic_iou_min"], c=BAD, ls="--", lw=.65)
        ax[0,i].set_title(method, loc="left", fontsize=11, fontweight="bold")
        ax[1,i].plot(t, arr(seq, "old_fp_px"), color=OLD, linestyle="--", lw=1.05)
        ax[1,i].plot(t, arr(seq, "new_fp_px"), color=NEW, lw=1.1)
        gates = ["old_q1_state", "old_q2_state", "new_q1_state", "new_q2_state"]
        handles = gate_state(ax[2,i], t, [[r[k] for r in seq] for k in gates],
                             ["Original Q1", "Original Q2", "Causal Q1", "Causal Q2"])
        ax[2,i].set_xlabel("Recorded exposure time (s)")
        for a in ax[:,i]:
            a.axvspan(contact_start, t[-1], color="#F2BC78", alpha=.35, zorder=-2)
            a.axvline(contact_start, color=BAD, lw=.60)
            a.grid(axis="y", alpha=.17)
            a.set_xlim(t[0], t[-1]+.12)
        for fid, text in ((345, "F345 new anchor"), (621, "F621 last anchor")):
            if seq[fid]["anchor_newly_delivered"] and yes(seq[fid]["anchor_newly_delivered"]):
                ax[0,i].axvline(t[fid], color="#577A68", lw=.65, ls=":")
                ax[0,i].text(t[fid], 1.032, text, color="#3B6854", fontsize=7.5, ha="center")
        ax[0,i].text(contact_start-.25, 1.032, "Contact", color=BAD, fontsize=7.5, ha="right")
        seq_source = []
        columns = ["frame_id", "frame_uid", "source_time_s", "old_iou", "fixed_iou", "new_iou",
                   "old_fp_px", "new_fp_px", *gates, "anchor_newly_delivered"]
        for r in seq:
            key = (method, int(r["frame_id"]))
            native = orig[key]
            refs = raw_refs(native)
            match = causal[key]
            new_mask = match["candidate_mask"]
            assert (native["exposure_uid"] == match["frame_uid"] == r["frame_uid"] and
                    refs["rgb"]["sha256"] == match["rgb"]["sha256"] == r["rgb_sha256"] and
                    refs["original_mask"]["sha256"] == r["old_mask_sha256"] and
                    (new_mask["sha256"] if new_mask else "") == r["new_mask_sha256"])
            seq_source.append([*(r[k] for k in columns), refs["rgb"]["sha256"],
                               refs["original_mask"]["sha256"],
                               new_mask["sha256"] if new_mask else None,
                               refs["visible_truth"]["sha256"]])
        source[method] = {"columns": columns+["rgb_sha256", "archived_mask_sha256", "new_mask_sha256",
                                             "visible_truth_sha256"],
                          "rows": seq_source}
    ax[0,0].set_ylabel("Visible-mask IoU")
    ax[1,0].set_ylabel("False-positive pixels")
    layout, labels = ax[0,0].get_legend_handles_labels()
    fig.legend(layout + [Patch(facecolor="#F2BC78", alpha=.35)] + handles,
               labels+["Contact period"]+[h.get_label() for h in handles],
               loc="lower center", ncol=4, frameon=False, fontsize=8, bbox_to_anchor=(.51, .018))
    return fig, {"contact_first_solver_time_s": contact_start,
                 "archive_asset_references": ORIGINAL, "causal_asset_references": CAUSAL,
                 "methods": source}


def overlay(ax, rgb, layers):
    ax.imshow(rgb)
    for label, color in layers:
        if not label.any():
            continue
        ax.contourf(label.astype(float), levels=[.5,1.5], colors=[color], alpha=.45)
        if not label.all():
            ax.contour(label, levels=[.5], colors=[color], linewidths=.47)


def iou(p, truth):
    count = np.count_nonzero
    return float(count(p & truth) / count(p | truth))


def overlays(raw_root, root, orig, causal, rows, config):
    fids = config["overlay_frames"]
    method = config["overlay_method"]
    rows = {int(r["frame_id"]):r for r in grouped(rows)[method]}
    fig, ax = plt.subplots(len(fids), 4, figsize=(12, 12.75), squeeze=False)
    fig.subplots_adjust(left=.138, right=.976, bottom=.066, top=.886, hspace=.205, wspace=.115)
    heading(fig, "Archived wrist images and visible-mask errors",
            f"CONTACT-COOBS-01 · {method} · {SCOPE}")
    records = []
    captions = {341:"Old early mismatch",345:"New detector anchor",803:"Old persistent miss",
                815:"Control window end",1000:"First contact exposure",1012:"Last contact exposure"}
    for j, fid in enumerate(fids):
        key = (method, fid)
        row = rows[fid]
        old_refs = raw_refs(orig[key])
        rgb_path = checked(raw_root, old_refs["rgb"]["path"], old_refs["rgb"]["sha256"])
        bgr = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
        rgb = cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        truth = read_mask(raw_root, old_refs["visible_truth"])
        prior = read_mask(raw_root, old_refs["original_mask"])
        new_ref = causal[key]["candidate_mask"]
        current = read_mask(root,new_ref)
        assert truth.shape == prior.shape == rgb.shape[:2]
        assert orig[key]["exposure_uid"] == row["frame_uid"]
        assert abs(iou(prior,truth) - real(row["old_iou"])) < 1e-10
        if current is not None:
            assert current.shape == truth.shape
            assert abs(iou(current,truth)-real(row["new_iou"])) < 1e-10
        old_fp = int(np.count_nonzero(prior & ~truth))
        old_fn = int(np.count_nonzero(truth & ~prior))
        assert old_fp == real(row["old_fp_px"]) and old_fn == real(row["old_fn_px"])
        new_fp = None if current is None else int(np.count_nonzero(current & ~truth))
        new_fn = None if current is None else int(np.count_nonzero(truth & ~current))
        if current is not None:
            assert new_fp == real(row["new_fp_px"]) and new_fn == real(row["new_fn_px"])
        safe_current = np.zeros_like(truth) if current is None else current
        v,u = np.nonzero(prior | safe_current | truth)
        pad = int(config["overlay_context_padding_px"])
        bottom,right = truth.shape
        x0,y0,x1,y1 = max(0,int(u.min())-pad),max(0,int(v.min())-pad),min(right,int(u.max())+pad+1),min(bottom,int(v.max())+pad+1)
        s = np.s_[y0:y1,x0:x1]
        ax[j,0].imshow(rgb)
        ax[j,0].add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,lw=.9,ec="#EED781"))
        overlay(ax[j,1],rgb[s], [(prior[s], "#80B8F6"), ((prior & ~truth)[s], FP), ((truth & ~prior)[s], FN)])
        if current is None:
            ax[j,2].imshow(rgb[s],alpha=.45)
            ax[j,2].text(.5,.5,"No candidate",transform=ax[j,2].transAxes,ha="center",
                         color="#513434",fontsize=11,fontweight="bold",bbox={"fc":"white","alpha":.82,"ec":"none"})
        else:
            overlay(ax[j,2],rgb[s],[(current[s],"#80B8F6"),((current & ~truth)[s],FP),((truth & ~current)[s],FN)])
        overlay(ax[j,3],rgb[s],[(truth[s],"#67D695")])
        for a in ax[j]:
            a.set_axis_off()
        top=ax[j,0].get_position().y1
        fig.text(.029,top-.004,f"F{fid:04d} · {float(row['source_time_s']):.3f} s",fontsize=9.4,weight="bold",va="top")
        score="none" if current is None else f"{iou(current,truth):.4f}"
        fig.text(.029,top-.026,f"{captions[fid]}\nIoU {iou(prior,truth):.4f} → {score}",
                 fontsize=8.1,color="#4F6276",va="top",linespacing=1.35)
        records.append({"frame_id":fid,"exposure_uid":row["frame_uid"],"source_step":orig[key]["source_step"],
                        "simulation_time_s":float(row["source_time_s"]),"source_group":orig[key]["parent_source_group"],
                        "stage":captions[fid], "native_shape_hw":list(truth.shape),"display_roi_xyxy_exclusive":[x0,y0,x1,y1],
                        "display_roi_derived_using_supervision":True,
                        "original_iou":iou(prior,truth),"new_iou":None if current is None else iou(current,truth),
                        "old_fp_px":old_fp,"new_fp_px":new_fp,"old_fn_px":old_fn,"new_fn_px":new_fn,
                        "archive_refs_relative_to":raw_root.name,"archive_refs":old_refs,
                        "new_mask_relative_to":root.name,"new_mask":new_ref})
    for a,label in zip(ax[0],("Full wrist RGB", "Original raster", "Causal candidate", "Offline visible truth")):
        box=a.get_position()
        fig.text((box.x0+box.x1)/2,.899,label,ha="center",color="#26394F",fontsize=10,weight="bold")
    fig.legend(handles=[Patch(facecolor="#80B8F6",label="Candidate"),Patch(facecolor=FP,label="False positive"),
                       Patch(facecolor=FN,label="False negative"),Patch(facecolor="#67D695",label="Offline visible truth")],
               loc="lower center",ncol=4,frameon=False,bbox_to_anchor=(.54,.018),fontsize=8.5)
    return fig, {"method":method,"exposures":records}


def mechanism(rows, archive, config):
    fig, ax = plt.subplots(2, 2, sharex=True, figsize=(11.4, 6.6), squeeze=False)
    fig.subplots_adjust(left=.096, right=.977, bottom=.155, top=.849, wspace=.205, hspace=.26)
    method = config["local_mechanism_method"]
    first,last = config["local_mechanism_frames"]
    seed = config["local_mechanism_orig_frame"]
    heading(fig, "Subpixel motion and raster centroid displacement",
            f"{method} · archived transforms F{first}–F{last}, seeded at F{seed} · {SCOPE}")
    source = {}
    for i, domain in enumerate(config["local_mechanism_domains"]):
        seq=sorted((r for r in rows if r["domain"]==domain and r["method"]==method),key=lambda r:int(r["frame_id"]))
        assert [int(r["frame_id"]) for r in seq] == [seed, *range(first,last+1)], domain
        color_keys=[("recursive",OLD,"--","Recursive raster"),
                    ("cumulative",NEW,"-","One rasterization"),
                    ("theoretical",FIX,":","Transformed reference centroid")]
        x=np.array([int(r["frame_id"]) for r in seq])
        possible = sum(yes(r["history_clip_possible"]) for r in seq)
        panel = "Full archived reference" if i==0 else "32 px interior reference"
        ax[0,i].set_title(f"{panel}  ·  clipping flagged at {possible}/{last-first+1}",
                          loc="left",fontsize=9.6,fontweight="bold")
        for j, axis in enumerate(("u","v")):
            for k,c,s,n in color_keys:
                ax[j,i].plot(x,arr(seq,f"{k}_centroid_delta_{axis}_px"),color=c,ls=s,lw=1.65,label=n)
            ax[j,i].grid(alpha=.2,lw=.65)
            ax[j,i].axhline(0,color="#A6B0BF",lw=.50)
        ax[1,i].set_xlabel("Original exposure ID")
        source[domain]=[{"frame_uid":archive[method,int(r["frame_id"])]["exposure_uid"],
                         "rgb_sha256":archive[method,int(r["frame_id"])]["rgb_sha256"],
                         **r} for r in seq]
    ax[0,0].set_ylabel("Horizontal centroid shift (px)")
    ax[1,0].set_ylabel("Vertical centroid shift (px)")
    fig.legend(*ax[0,0].get_legend_handles_labels(),loc="lower center",ncol=3,frameon=False,bbox_to_anchor=(.55,.046))
    fig.text(.096,.017,"Theoretical displacement is calculated from the fitted transforms, without an independent pose measurement.",
             fontsize=8.2,color="#526277")
    return fig, {"local_control_seed_frame":seed,"domains":source,"method":method}


def outcomes(transitions, contact, config):
    fig, ax = plt.subplots(2,2,figsize=(11.7,7.9),gridspec_kw={"height_ratios":[1,1.3]})
    fig.subplots_adjust(left=.152,right=.974,top=.828,bottom=.123,hspace=.54,wspace=.24)
    heading(fig, "Candidate transitions and the 13 contact exposures",
            f"CONTACT-COOBS-01 · {SCOPE}")
    keys=[("GOOD","#4B9D82","New IoU ≥ 0.50"),("BAD","#D47453","New IoU < 0.50"),
          ("NO_CANDIDATE","#D3D9E2","Candidate missing"),("UNSCORED","#ACA3BD","No visible-mask score")]
    bars={r["method"]: [] for r in transitions if r["sequence"]=="CONTACT"}
    for r in transitions:
        if r["sequence"]=="CONTACT":
            bars[r["method"]].append(r)
    seq=grouped(contact)
    first,last=config["contact_exposure_frames"]
    values = [real(r[k]) for rows in seq.values() for r in rows for k in ("old_iou","fixed_iou","new_iou")]
    finite = [x for x in values if np.isfinite(x)] + [config["diagnostic_iou_min"]]
    scale = (max(0.,min(finite)-.015), min(1.,max(finite)+.015))
    for i, (method, rows) in enumerate(seq.items()):
        assert [int(r["frame_id"]) for r in rows] == list(range(first,last+1))
        g=ax[0,i]
        g.set_title(method,loc="left",fontsize=10.9,weight="bold")
        trans={(r["old_label"].upper(),r["new_label"].upper()):int(r["exposures"]) for r in bars[method]}
        known_new={k for k,_,_ in keys}
        extra={b for a,b in trans if a in {"GOOD","BAD"} and b not in known_new}
        if extra:
            raise ValueError(f"Unknown transition labels: {extra}")
        for y, (cohort,count) in enumerate((("GOOD",799),("BAD",214))):
            assert sum(v for (a,_),v in trans.items() if a==cohort) == count
            left=0.
            for label,color,_ in keys:
                n=trans.get((cohort,label),0)
                frac=n/count*100
                g.barh(y,frac,left=left,height=.47,color=color)
                if frac>=8:
                    g.text(left+frac/2,y,str(n),ha="center",va="center",fontsize=8.5)
                left+=frac
        g.set_yticks([0,1],["Original good (799)","Original bad (214)"] if i==0 else ["",""])
        g.invert_yaxis()
        g.set_xlim(0,100)
        g.set_xlabel("Share of each original cohort (%)")
        g.grid(axis="x",alpha=.18)
        g.spines["left"].set_visible(False)
        b=ax[1,i]
        x=np.array([int(r["frame_id"]) for r in rows])
        for k,c,style,n in (("old_iou",OLD,"--","Recursive raster"),("fixed_iou",FIX,":","Cumulative, motion fixed"),
                            ("new_iou",NEW,"-","Cumulative, causal replay")):
            b.plot(x,arr(rows,k),color=c,ls=style,lw=1.25,label=n,marker="o",ms=2.4)
        b.axhline(config["diagnostic_iou_min"],c=BAD,lw=.68,ls="--")
        b.set_ylim(*scale)
        b.set_xticks(x[::2])
        b.set_xlabel("Archived contact exposure ID")
        b.grid(alpha=.17)
        qualified = [r for r in rows if real(r["new_iou"]) >= config["diagnostic_iou_min"]]
        allowed = [sum(r[f"new_{gate}_state"] == "VALID" for r in qualified) for gate in ("q1","q2")]
        overlaps = [sum(yes(r[f"causal_{gate}_qualified_coobs"]) for r in rows) for gate in ("Q1","Q2")]
        b.set_title(f"Causal qualified {len(qualified)}/13  |  Q1 allows {allowed[0]}  |  Q2 allows {allowed[1]}\n"
                    f"Qualified with tactile, Q1 {overlaps[0]}  |  Q2 {overlaps[1]}",
                    loc="left",fontsize=8.7,color="#39506A")
    ax[1,0].set_ylabel("Visible-mask IoU")
    lines, names = ax[1,0].get_legend_handles_labels()
    fig.legend(handles=[Patch(facecolor=c,label=n) for _,c,n in keys],loc="upper center",
               ncol=4,frameon=False,bbox_to_anchor=(.55,.882),fontsize=8)
    fig.legend(lines,names,loc="lower center",ncol=3,frameon=False,bbox_to_anchor=(.55,.027))
    return fig, {"original_to_candidate_transitions":bars,"contact_exposures":seq,
                 "denominators_per_method":{"original_good":799,"original_bad":214}}


def save(fig, data, slug, description, dependencies, config, root, out):
    outputs=[]
    for extension, folder in (("png","thesis_png"),("pdf","thesis_pdf")):
        path=out/folder/f"{slug}.{extension}"
        path.parent.mkdir(parents=True,exist_ok=True)
        meta={"Title":description}
        if extension=="pdf":
            meta.update(CreationDate=None, ModDate=None, Creator="SIM-VT-MASK-PROP-01")
        fig.savefig(path,dpi=config["dpi"],metadata=meta)
        outputs.append({"path":path.relative_to(out).as_posix(),"sha256":sh(path)})
    plt.close(fig)
    path=out/"source_data"/f"{slug}.json"
    path.parent.mkdir(parents=True,exist_ok=True)
    doc={"figure":slug,"description":description,"scope":config["scope"],"version":root.name,
         "quality_parent":config["quality_parent"],"contact_parent":config["contact_parent"],
         "inputs":[ref(p,root.parent) for p in dependencies],"data":data}
    path.write_text(json.dumps(doc,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    outputs.append({"path":path.relative_to(out).as_posix(),"sha256":sh(path)})
    return {"figure":slug,"description":description,"artifacts":outputs,"input_refs":doc["inputs"]}


def main(root, out):
    cv2.setNumThreads(1)
    if out != root/"figures" and root not in out.parents:
        raise ValueError("Figure outputs must stay in the new research version")
    config=js(root/CONFIG)
    versions=root.parent
    raw=(versions/config["contact_parent"]).resolve(strict=True)
    quality=(versions/config["quality_parent"]).resolve(strict=True)
    original={ (r["method"],int(r["frame_id"])):r for r in tab(quality/ORIGINAL) }
    causal={ (r["method"],int(r["frame_id"])):r for r in read_jsonl(root/CAUSAL) }
    if len(original)!=2026 or len(causal)!=2026:
        raise ValueError("Incomplete CONTACT original or new candidate inputs")
    rows=tab(root/SCORES)
    events=js(quality/EVENTS)
    out.mkdir(parents=True,exist_ok=True)
    fig1=timeline(rows,events,original,causal,config)
    fig2=overlays(raw,root,original,causal,rows,config)
    fig3=mechanism(tab(root/LOCAL),original,config)
    fig4=outcomes(tab(root/TRANSITIONS),tab(root/CONTACT),config)
    manifest = [save(fig,data,slug,desc,inputs,config,root,out) for (fig,data),slug,desc,inputs in [
        (fig1,"F01_accuracy_gate_timeline","Original, fixed-transform and causal candidate accuracy and recorded quality decisions",
         [root/SCORES,root/CAUSAL,root/FIXED,quality/ORIGINAL,quality/EVENTS]),
        (fig2,"F02_archived_wrist_masks","Recorded wrist images, original/candidate masks and offline visible supervision",
         [root/SCORES,root/CAUSAL,quality/ORIGINAL]),
        (fig3,"F03_fixed_transform_centroids","Fixed-motion centroid shifts with original and 32 px interior reference areas",
         [root/LOCAL,quality/ORIGINAL]),
        (fig4,"F04_transitions_contact","Cohort transitions and accuracy for the 13 original contact exposures",
         [root/TRANSITIONS,root/CONTACT,root/FIXED])]]
    result={"figure_count":len(manifest),"render_scope":config["scope"],"path_base":"figures",
             "script":ref(Path(__file__).resolve(),versions),"configuration":ref(root/CONFIG,versions),
            "algorithm_freeze":ref(root/"configs/causal_mask_prop_freeze.json", versions),
            "environment":{"python":platform.python_version(),"opencv":cv2.__version__,
                           "numpy":np.__version__,"matplotlib":matplotlib.__version__},
            "new_mujoco_steps":0,"new_yolo_calls":0,"new_simulation_renders":0,"figures":manifest}
    (out/"figure_manifest.json").write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    cli.add_argument("--output",type=Path)
    args=cli.parse_args()
    root=args.root.resolve(strict=True)
    main(root,(args.output or root/"figures").resolve())
