"""Draw five region-recovery figures from the sealed archive and scored results."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import platform

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from PIL import Image
import numpy as np


CONFIG = "configs/region_figure_protocol.json"
BASE_SCORES = "results/causal_replay_per_frame.csv"
RUN = "predictions/recovery/CONTACT__nominal/rows.jsonl"
AUDIT = "results/region_source_by_frame.csv"
AUDIT_SEAL = "supervision/region_source_seal.json"
REGION_PROTOCOL = "configs/region_source_audit.json"
EVAL_SEAL = "results/recovery_scoring_receipt.json"
SCORES = "results/recovery_per_frame.csv"
CONTACT = "results/contact_13_frames_comparison.csv"
CONTRIBUTIONS = "results/source_recovery_contributions.csv"
GATES = "results/gate_metrics_by_sequence.csv"
ARMS = ("M0", "M1", "M2", "M3", "M4")
METHODS = ("V1", "V2")
CLASSES = ("R1", "R2", "R3", "UNKNOWN")
ARM_NAME = {
    "M0": "M0 · base", "M1": "M1 · appearance", "M2": "M2 · geometry",
    "M3": "M3 · joint", "M4": "M4 · reject all",
}
ARM_COLOR = {"M0": "#5C6C82", "M1": "#A34B77", "M2": "#715AC2", "M3": "#118570", "M4": "#9B9EAA"}
SOURCE_COLOR = {"R1": "#19C99E", "R2": "#FFC15D", "R3": "#CC65E5", "UNKNOWN": "#A6AAB5"}
SOURCE_NAME = {
    "R1": "R1 · lost since anchor", "R2": "R2 · anchor mask missed",
    "R3": "R3 · newly visible", "UNKNOWN": "Unresolved source",
}
FALSE_POS = "#EF6B75"
FALSE_NEG = "#FFC257"
TRUE_POS = "#4ADBBC"
LIGHT = "#EFF3F7"
INK = "#243449"
GRAY = "#617389"
EMPTY = ("", "None", "null", "-", None)


def setup():
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 9,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.labelcolor": INK, "text.color": INK,
        "legend.labelcolor": INK, "pdf.fonttype": 42,
        "savefig.facecolor": "white", "figure.facecolor": "white",
        "axes.edgecolor": "#BAC5D1", "xtick.color": GRAY, "ytick.color": GRAY,
    })


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            h.update(block)
    return h.hexdigest()


def ref(path, versions):
    return {"relative_to_versions_root": path.relative_to(versions).as_posix(),
            "sha256": sha(path), "bytes": path.stat().st_size}


def checked(base, key, digest):
    f = (base / key).resolve(strict=True)
    if base not in f.parents or sha(f) != digest:
        raise ValueError(f"Source identity mismatch for {key}")
    return f


def tab(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def number(value):
    return float(value) if value not in EMPTY else None


def integer(value):
    result = number(value)
    return int(result) if result is not None else None


def flag(value):
    return str(value).lower() in {"1", "true", "yes"}


def relevant(record, cfg):
    seq = record.get("sequence")
    branch = record.get("branch", record.get("observation_branch"))
    return seq == cfg["sequence"] and branch == cfg["branch"]


def keyed(rows, keys):
    index = {}
    for r in rows:
        key = tuple(r[k] for k in keys)
        if key in index:
            raise ValueError(f"Nonunique record {key}")
        index[key] = r
    return index


def lookup(idx, method, fid, *other):
    return idx[(method, str(fid), *other)]


def head(fig, title, caption, cfg):
    fig.text(.078, .975, title, fontsize=19, weight="bold", va="top")
    fig.text(.079, .934, f"{cfg['scope']}  |  {caption}", fontsize=9.1, color=GRAY, va="top")


def grid(axis):
    axis.grid(axis="y", color="#E1E8F0", lw=.55)
    axis.set_axisbelow(True)


def rgb_image(path):
    with Image.open(path) as image:
        return np.asarray(image.convert("RGB"))


def color(value):
    return np.asarray(matplotlib.colors.to_rgb(value), dtype=float)


def blend(im, mask, hue, fraction):
    if mask.any():
        im[mask] = (1 - fraction)*im[mask] + fraction*color(hue)


def outline(ax, mask, hue, width):
    if mask.any() and not mask.all():
        ax.contour(mask, levels=[.5], colors=[hue], linewidths=width, alpha=.95)


def limits(masks, padding=27):
    mask = np.logical_or.reduce(masks)
    y, x = np.nonzero(mask)
    height, width = mask.shape
    if not len(x):
        return (-.5, width-.5, height-.5, -.5)
    # The crop is solely for plot legibility. Preserve native snapshot coordinates in numerical data.
    low_x, high_x = max(0, int(x.min()) - padding), min(width-1, int(x.max()) + padding)
    low_y, high_y = max(0, int(y.min()) - padding), min(height-1, int(y.max()) + padding)
    middle_x = (high_x + low_x) / 2
    middle_y = (high_y + low_y) / 2
    radius_x = max((high_x-low_x)/2, (high_y-low_y)*.72)
    radius_y = max((high_y-low_y)/2, (high_x-low_x)*.28)
    return (max(-.5,middle_x-radius_x), min(width-.5,middle_x+radius_x),
            min(height-.5,middle_y+radius_y), max(-.5,middle_y-radius_y))


def panel(ax, im, crop, title=None):
    ax.imshow(im, interpolation="nearest")
    ax.set_xlim(crop[0], crop[1])
    ax.set_ylim(crop[2], crop[3])
    ax.set_axis_off()
    if title:
        ax.set_title(title, size=8.1, pad=4, loc="left")


def baseline_asset(root, base_version, row):
    claim = row["new_mask_path"], row["new_mask_sha256"]
    if not all(claim):
        raise ValueError(f"No base raster in representative exposure {row['frame_id']}")
    base = np.load(checked(base_version, *claim), allow_pickle=False).astype(bool, copy=False)
    return base, {"relative_to_versions_root": (base_version / claim[0]).relative_to(root.parent).as_posix(),
                  "sha256": claim[1]}


def truth_asset(root, row):
    claim = row["truth_path"], row["truth_sha256"]
    truth = np.load(checked(root.parent, *claim), allow_pickle=False).astype(bool, copy=False)
    return truth, {"relative_to_versions_root": claim[0], "sha256": claim[1]}


def archived_im(root, row):
    claim = row["rgb_path"], row["rgb_sha256"]
    image = rgb_image(checked(root.parent, *claim))
    return image, {"relative_to_versions_root": claim[0], "sha256": claim[1]}


def source_map(root, row, method):
    key, digest = row["classification_map_path"], row["classification_map_sha256"]
    base = root if key.startswith("supervision/") else root.parent
    with np.load(checked(base, key, digest), allow_pickle=False) as raster:
        labels = raster[method]
        reason = raster[method+"_r3_reason"] if method+"_r3_reason" in raster else None
    if labels.dtype != np.uint8 or not set(np.unique(labels)).issubset({0,1,2,3,4}):
        raise ValueError("Unknown region-source class encoding")
    return labels, reason, {"relative_to_versions_root": (base / key).relative_to(root.parent).as_posix(),
                           "sha256": digest, "mask_channel": method}


def label_source_map(labels):
    result = np.full((*labels.shape,3), color("#142131"), dtype=float)
    for i, name in enumerate(CLASSES, start=1):
        result[labels == i] = color(SOURCE_COLOR[name])
    return result


def record_exposure(row):
    return {k: row.get(k) for k in ("sequence", "branch", "method", "arm", "frame_id", "frame_uid",
                                    "source_step", "source_time_s", "delivery_step", "delivery_time_s",
                                    "anchor_frame_id", "physical_source_group_id", "rollout_id")}


def provenance_figure(root, cfg, base, p0, runtime):
    method = cfg["representative_method"]
    anchor = cfg["anchor_example"]
    selected = [anchor, *cfg["region_source_examples"]]
    baseline = root.parent / cfg["baseline_version"]
    fig, axes = plt.subplots(2, len(selected), figsize=(11.4,6.25),
                             gridspec_kw={"height_ratios":[1.05,1.]})
    fig.subplots_adjust(top=.845, bottom=.13, left=.06, right=.975, wspace=.055, hspace=.21)
    head(fig,"Where the baseline missed visible surface",
         f"{method} · source labels use independent offline geometry and visibility",cfg)
    payload=[]
    for column, fid in enumerate(selected):
        row = lookup(base, method, fid)
        image, rgb = archived_im(root,row)
        truth, truth_ref = truth_asset(root,row)
        mask, mask_ref = baseline_asset(root,baseline,row)
        crop = limits([truth,mask])
        top,bottom=axes[:,column]
        panel(top,image,crop, f"{'Last accepted detector' if fid==anchor else 'Contact exposure'}   f{fid}")
        outline(top,mask,"white",.7)
        if fid == anchor:
            claim = runtime[method,fid]["accepted_anchor"]
            if claim is None:
                raise ValueError("Figure anchor is not a legal admitted observation")
            pred = np.load(checked(root.parent,claim["path"],claim["sha256"]), allow_pickle=False).astype(bool, copy=False)
            if not np.array_equal(mask,pred):
                raise ValueError("Anchor seed differs from its detector mask")
            image_anchor = image.astype(float)/255
            blend(image_anchor,truth & ~mask, FALSE_NEG,.88)
            blend(image_anchor,mask, TRUE_POS,.6)
            panel(bottom,image_anchor,crop,"Detector coverage and visible omission")
            payload.append({"exposure":record_exposure(row),"rgb":rgb,"visible_truth":truth_ref,
                "baseline_mask":mask_ref,"detector_anchor":claim,"predicted_px":int(mask.sum()),
                "visible_px":int(truth.sum()),"visible_omitted_px":int((truth & ~mask).sum()),"crop_edges_xyxy":crop})
            continue
        item = lookup(p0,method,fid)
        cls, reason, cref = source_map(root,item,method)
        if not np.array_equal((cls>0),(truth & ~mask)):
            raise ValueError("Independent region sources do not partition baseline false negatives")
        panel(bottom,label_source_map(cls),crop,"Offline attribution of omitted pixels")
        outline(bottom,truth,"white",.42)
        counts={name:int((cls==i).sum()) for i,name in enumerate(CLASSES,1)}
        if any(n != integer(item[("unknown" if k == "UNKNOWN" else k)+"_px"]) for k,n in counts.items()):
            raise ValueError("Representative NPZ-count mismatch against the independent source audit")
        reason_counts={} if reason is None else {str(k):int(v) for k,v in sorted(Counter(reason[cls==3]).items())}
        payload.append({"exposure":record_exposure(row),"rgb":rgb,"visible_truth":truth_ref,"baseline_mask":mask_ref,
             "offline_class_map":cref,"source_counts":counts,"r3_subtypes_encoded":reason_counts,"crop_edges_xyxy":crop,
             "anchor_frame_id":integer(item["anchor_frame_id"]),"note":"Source class on each displayed current pixel only"})
    fig.legend(handles=[Line2D([0],[0],color=GRAY,lw=1,label="Baseline outline in upper row"),
                        *[Patch(fc=SOURCE_COLOR[key],label=SOURCE_NAME[key]) for key in CLASSES],
                        Patch(fc=TRUE_POS,label="Anchor detector coverage")],
               ncol=3,frameon=False,loc="lower center",bbox_to_anchor=(.52,.014),fontsize=8)
    return fig, {"snapshot_lineage":payload,
                 "source_contract":{"R1":"same observed area included in detector at anchor",
                 "R2":"same observed area omitted by detector at anchor",
                 "R3":"strict projection or depth proof of prior non-observation",
                 "UNKNOWN":"ambiguous source; retained as its own class"}}


def recover_rasters(root,row):
    item = row["asset"]
    if item is None:
        raise ValueError("A predefined representative exposure has no recovery raster")
    with np.load(checked(root,item["path"],item["sha256"]), allow_pickle=False) as archive:
        keys = ("base", "appearance", "geometry", "joint", "unknown", "search")
        result = {key: archive[key].astype(bool,copy=False) for key in keys}
    b,a,g,j,u,s = (result[key] for key in keys)
    if not np.array_equal(j,a & g) or ((a | g | j) & b).any():
        raise ValueError("Recorded recovery rasters violate the union/intersection contract")
    return result,{"relative_to_versions_root":(root/item["path"]).relative_to(root.parent).as_posix(),
                  "sha256":item["sha256"],"npz_channels":list(keys)}


def mask_figure(root,cfg,base,runtime,scores):
    method = cfg["representative_method"]
    selected = cfg["mask_examples"]
    fig, axes = plt.subplots(len(selected),5,figsize=(12.7,10.6))
    fig.subplots_adjust(top=.864,bottom=.125,left=.083,right=.971,wspace=.065,hspace=.16)
    head(fig,"Recovery in the archived wrist images",
         f"{method} · complete frame coordinates are preserved in the numerical source",cfg)
    labels=("Stored RGB", "M0 · base mask", "Current support", "M3 · base + joint", "M3 · offline error")
    for axis,label in zip(axes[0],labels):
        axis.set_title(label,loc="left",fontweight="bold",fontsize=8.6,pad=9)
    data=[]
    for i,fid in enumerate(selected):
        row=lookup(base,method,fid)
        image,rgbref=archived_im(root,row)
        truth,trref=truth_asset(root,row)
        p, pref= recover_rasters(root,runtime[method,fid])
        b,a,g,j,u,s = (p[k] for k in ("base","appearance","geometry","joint","unknown","search"))
        previous, previous_ref=baseline_asset(root,root.parent/cfg["baseline_version"],row)
        if not np.array_equal(b,previous):
            raise ValueError("Representative frame M0 is not equal to the frozen propagation baseline")
        crop=limits([b | j,truth,s])
        base_img=image.astype(float)/255.
        panel(axes[i,0],base_img,crop)
        before=base_img.copy()
        blend(before,b,TRUE_POS,.49)
        panel(axes[i,1],before,crop)
        outline(axes[i,1],b,"white",.58)
        support=base_img.copy()
        blend(support,u,GRAY,.32)
        blend(support,a & ~g,ARM_COLOR["M1"],.88)
        blend(support,g & ~a,ARM_COLOR["M2"],.88)
        blend(support,j,TRUE_POS,.88)
        panel(axes[i,2],support,crop)
        outline(axes[i,2],s,"white",.42)
        after=base_img.copy()
        blend(after,b,TRUE_POS,.37)
        blend(after,j,TRUE_POS,.95)
        panel(axes[i,3],after,crop)
        outline(axes[i,3],b|j,"white",.58)
        m3=b|j
        valid=base_img.copy()
        tp,fp,fn=m3&truth,m3&~truth,truth&~m3
        blend(valid,tp,TRUE_POS,.56)
        blend(valid,fp,FALSE_POS,.92)
        blend(valid,fn,FALSE_NEG,.89)
        panel(axes[i,4],valid,crop)
        rec=lookup(scores,method,fid,"M3")
        before_score=lookup(scores,method,fid,"M0")
        metrics={k:int(v.sum()) for k,v in {"tp_px":tp,"fp_px":fp,"fn_px":fn}.items()}
        base_metrics={k:int(v.sum()) for k,v in {"tp_px":b&truth,"fp_px":b&~truth,"fn_px":truth&~b}.items()}
        if any(metrics[k]!=integer(rec[k]) for k in metrics) or any(
                base_metrics[k]!=integer(before_score[k]) for k in base_metrics):
            raise ValueError("Representative M0 or M3 raster disagrees with the score ledger")
        for col,k in ((1,before_score),(3,rec)):
            axes[i,col].text(.99,.025,f"IoU {float(k['iou']):.3f}",va="bottom",ha="right",
                         transform=axes[i,col].transAxes, color="white",fontsize=7.3,
                         bbox=dict(facecolor="#1E2836",edgecolor="none",alpha=.78,pad=2))
        axes[i,0].text(-.055,.5,f"f{fid}",size=8.8,weight="bold",rotation=90,va="center",
                      transform=axes[i,0].transAxes)
        data.append({"exposure":record_exposure(row),"rgb":rgbref,"visible_truth":trref,"m0_mask":previous_ref,
            "recovery_rasters":pref,"counts":{k:int(v.sum()) for k,v in p.items()},"display_crop_edges":crop,
            "evaluation_m3":{**metrics,"iou":float(rec["iou"])},
            "evaluation_m0":{**base_metrics,"iou":float(before_score["iou"])}})
    handles=[Patch(fc=ARM_COLOR["M1"],label="Appearance only"),Patch(fc=ARM_COLOR["M2"],label="Geometry only"),
             Patch(fc=TRUE_POS,label="Joint support / final true positive"),Patch(fc=GRAY,label="Unknown support"),
             Patch(fc=FALSE_POS,label="False positive · offline"),Patch(fc=FALSE_NEG,label="False negative · offline")]
    fig.legend(handles=handles,loc="lower center",bbox_to_anchor=(.53,.026),ncol=3,fontsize=8.2,frameon=False)
    return fig,{"snapshot_lineage":data,"rendering":"native pixel overlays; crop is a display setting only"}


def contributions_figure(contributions,cfg):
    fig,axes=plt.subplots(2,2,figsize=(11.2,7.15),sharey=True)
    fig.subplots_adjust(top=.842,bottom=.157,left=.10,right=.97,wspace=.10,hspace=.41)
    head(fig,"Which omitted regions were recovered",
         "Per-pixel source audit · rates include only the stated source denominator; rows remain method-paired",cfg)
    data={}
    ticks=range(len(CLASSES))
    highest=max((number(r["recovered_fraction"]) or 0 for r in contributions
                 if r["window"] in {"whole","contact13"} and r["arm"] in {"M1","M2","M3"}), default=0)
    chart_top=min(111,max(8,100*highest*1.22))
    for i,window in enumerate(("whole","contact13")):
        for j,method in enumerate(METHODS):
            ax=axes[i,j]
            grid(ax)
            index=keyed([r for r in contributions if r["window"]==window and r["method"]==method],("arm","source"))
            labels=[]
            for c in CLASSES:
                n=integer(index[("M3",c)]["opportunity_px"])
                title = "Unknown" if c == "UNKNOWN" else c
                labels.append(f"{title}\n{n:,} px" if n else f"{title}\nno opportunity")
            for shift,arm in zip((-.245,0,.245),("M1","M2","M3")):
                y=[]
                for t,cls in zip(ticks,CLASSES):
                    r=index[(arm,cls)]
                    n=integer(r["opportunity_px"])
                    hit=integer(r["recovered_px"])
                    val=number(r["recovered_fraction"])
                    if n and hit is None:
                        raise ValueError("Positive opportunity with no measured recovered count")
                    if n and not np.isclose(val,hit/n,rtol=0,atol=1e-10):
                        raise ValueError("Source contribution fractions inconsistent")
                    if n:
                        y.append(100*val)
                    else:
                        y.append(0)
                    if arm=="M3" and n:
                        ax.annotate(f"{hit:,}",(t+shift,y[-1]),xytext=(0,3),textcoords="offset points",
                                    ha="center",va="bottom",fontsize=6.7,color="#166958")
                ax.bar(np.arange(len(CLASSES))+shift,y,width=.208,color=ARM_COLOR[arm],label=ARM_NAME[arm])
            ax.set_xticks(list(ticks),labels,fontsize=8)
            ax.set_title(f"{method} · {'all CONTACT frames' if i==0 else '13 contact exposures'}",loc="left",
                         fontsize=10,fontweight="bold",pad=5)
            if j==0:
                ax.set_ylabel("Recovered / omitted (%)")
            ax.set_ylim(0,chart_top)
            data[method+":"+window] = list(index.values())
    fig.legend(handles=[Patch(fc=ARM_COLOR[arm],label=ARM_NAME[arm]) for arm in ("M1","M2","M3")],
               ncol=3,frameon=False,loc="lower center",bbox_to_anchor=(.54,.037),fontsize=8.7)
    fig.text(.52,.016,"Tick labels give omitted pixel-occurrence counts. Green labels give M3 recovered counts.",
             ha="center",fontsize=7.7,color=GRAY)
    return fig,{"per_source_contributions":data,"unit":"pixel occurrences summed across exposures within one method"}


def contact_figure(contact,cfg):
    first,last=cfg["contact_first"],cfg["contact_last"]
    frames=np.arange(first,last+1)
    fig,axes=plt.subplots(4,2,figsize=(11.3,8.35),sharex="col")
    fig.subplots_adjust(top=.848,bottom=.128,left=.104,right=.97,wspace=.19,hspace=.19)
    head(fig,"Thirteen contact exposures",
         "Unique input exposures · rejected-all has no candidate and no mask score",cfg)
    index=keyed(contact,("method","frame_id","arm"))
    payload={}
    for j,method in enumerate(METHODS):
        axes[0,j].set_title(method,fontsize=11,fontweight="bold")
        for i,metric in enumerate(("iou","tp_px","fp_px","fn_px")):
            ax=axes[i,j]
            grid(ax)
            if i==0:
                ax.axhline(cfg["diagnostic_iou_min"], color="#AB5353",lw=1.1,ls=":")
            for arm,style in zip(ARMS[:-1],("--",":","-." ,"-")):
                vals=[number(lookup(index,method,fid,arm)[metric]) for fid in frames]
                ax.plot(frames,np.asarray(vals,float),color=ARM_COLOR[arm],lw=1.5 if arm=="M3" else 1.,
                        marker="o" if arm=="M3" else None,ms=2.8,ls=style,alpha=.95)
            if j==0:
                ax.set_ylabel({"iou":"Visible IoU","tp_px":"True positive (px)",
                               "fp_px":"False positive (px)","fn_px":"False negative (px)"}[metric])
            if i==0:
                iou_values=[number(lookup(index,method,fid,arm)["iou"]) for fid in frames for arm in ARMS[:-1]]
                iou_values=[v for v in iou_values if v is not None]+[cfg["diagnostic_iou_min"]]
                ax.set_ylim(max(0,min(iou_values)-.025),min(1,max(iou_values)+.027))
            if metric!="iou":
                ax.ticklabel_format(style="plain",axis="y")
        ax=axes[-1,j]
        ax.set_xticks(frames[::2])
        ax.set_xlim(first-.4,last+.4)
        ax.set_xlabel("Archived exposure ID")
        payload[method]=[lookup(index,method,fid,arm) for fid in frames for arm in ARMS]
    fig.legend(handles=[Line2D([],[],color=ARM_COLOR[arm],label=ARM_NAME[arm],ls=style)
                        for arm,style in zip(ARMS[:-1],("--",":","-.","-"))]+
                       [Line2D([],[],color="#AB5353",label="IoU ≥ 0.50",ls=":")],
               ncol=5,frameon=False,loc="lower center",bbox_to_anchor=(.55,.022),fontsize=8.4)
    return fig,{"frames":frames.tolist(),"method_arm_frame_scores":payload}


def gates_figure(gates,contact,cfg):
    fig,axes=plt.subplots(2,2,figsize=(12.15,7.7))
    fig.subplots_adjust(top=.849,bottom=.132,left=.106,right=.976,wspace=.24,hspace=.37)
    head(fig,"Frozen quality gates and qualifying evidence",
         "Accepted candidate, IoU-qualified acceptance and tactile co-observation have separate counts",cfg)
    baseline=keyed(gates,("method","arm","gate"))
    values=keyed(contact,("method","frame_id","arm"))
    payload={}
    for j,method in enumerate(METHODS):
        for i,window in enumerate(("whole","contact13")):
            ax=axes[i,j]
            grid(ax)
            ax.set_title(f"{method} · {'all CONTACT frames' if i==0 else '13 contact exposures'}",
                         fontsize=10,fontweight="bold",loc="left",pad=6)
            output=[]
            for k,g in enumerate(("Q1","Q2")):
                for a,arm in enumerate(ARMS):
                    key=(method,arm,g)
                    if key not in baseline and (method,arm,g.lower()) in baseline:
                        key=(method,arm,g.lower())
                    rec=baseline[key]
                    accepted=integer(rec["accepted" if i==0 else "contact_candidate_accepted"])
                    qualified=integer(rec["good_accepted" if i==0 else "contact_qualified_accepted"])
                    overlap=None
                    if i==1:
                        fids=range(cfg["contact_first"],cfg["contact_last"]+1)
                        cover=[lookup(values,method,f,arm) for f in fids]
                        co_field=g.lower()+"_qualified_coobs"
                        if any(co_field not in c for c in cover):
                            raise ValueError("Missing claimed contact co-observation column")
                        overlap=sum(flag(c[co_field]) for c in cover)
                    if accepted is None or qualified is None or not 0 <= (overlap or 0) <= qualified <= accepted:
                        raise ValueError("Inconsistent acceptance/co-observation counts")
                    x=a+(k-.5)*.375
                    col=ARM_COLOR[arm]
                    ax.bar(x,accepted,width=.32,facecolor="white",edgecolor=col,lw=1.35,
                           linestyle="-" if k==0 else "--",zorder=3)
                    ax.bar(x,qualified,width=.32,facecolor=col,edgecolor="none",alpha=.63 if k else .89,zorder=4)
                    if overlap:
                        ax.scatter(x,overlap,c="#122337",marker="D",s=12,zorder=5)
                    if accepted:
                        ax.text(x,accepted+(18 if i==0 else .27),str(qualified),va="bottom",ha="center",
                                fontsize=6.65,color=col)
                    output.append({"method":method,"arm":arm,"gate":g,"window":window,
                                   "accepted_candidates":accepted,
                                   "accepted_and_iou_qualified":qualified,"qualified_coobservation_count":overlap})
            ax.set_xticks(range(len(ARMS)),ARMS)
            ax.set_xlim(-.53,len(ARMS)-.47)
            ax.set_ylim(0,1120 if i==0 else 14.75)
            if i==1:
                ax.set_yticks([0,3,6,9,13])
            if j==0:
                ax.set_ylabel("Exposure count")
            payload[method+":"+window]=output
    fig.legend(handles=[Patch(fc="white",ec=GRAY,label="Accepted candidates"),
                        Patch(fc=TRUE_POS,label="Accepted AND IoU-qualified"),
                        Line2D([],[],marker="D",ls="none",color="#122337",label="Also nonzero tactile during valid delivery"),
                        Line2D([],[],color=GRAY,ls="-",label="Q1 · left"),Line2D([],[],color=GRAY,ls="--",label="Q2 · right")],
               loc="lower center",bbox_to_anchor=(.55,.03),ncol=3,frameon=False,fontsize=8.1)
    return fig,{"gate_outcomes":payload}


def save_figure(fig, payload, slug, desc, sources, root, cfg, out):
    artifacts=[]
    for ext,folder in (("png","thesis_png"),("pdf","thesis_pdf")):
        target=out/folder/(slug+"."+ext)
        target.parent.mkdir(parents=True,exist_ok=True)
        if target.exists():
            raise FileExistsError(target)
        metadata={"Title":desc}
        if ext=="pdf":
            metadata.update(CreationDate=None,ModDate=None,Creator=cfg["task"])
        fig.savefig(target,dpi=cfg["figure_dpi"],metadata=metadata)
        artifacts.append({"path":target.relative_to(out).as_posix(),"sha256":sha(target),"bytes":target.stat().st_size})
    plt.close(fig)
    target=out/"numerical_sources"/(slug+".json")
    target.parent.mkdir(parents=True,exist_ok=True)
    source_refs=[ref(p,root.parent) for p in sources]
    metadata={"figure":slug,"description":desc,"scope":cfg["scope"],"version":root.name,
              "baseline_version":cfg["baseline_version"],"contact_version":cfg["contact_version"],
              "inputs":source_refs,"script":ref(Path(__file__).resolve(),root.parent),
              "configuration":ref(root/CONFIG,root.parent),"data":payload}
    with target.open("x",encoding="utf-8") as stream:
        json.dump(metadata,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write("\n")
    artifacts.append({"path":target.relative_to(out).as_posix(),"sha256":sha(target),"bytes":target.stat().st_size})
    return {"figure":slug,"description":desc,"input_refs":source_refs,"artifacts":artifacts}


def main(root,out):
    if root not in out.parents:
        raise ValueError("Figures and temporary builds must stay within the research directory")
    setup()
    cfg=json.loads((root/CONFIG).read_bytes())
    seal=json.loads((root/EVAL_SEAL).read_bytes())
    if seal["status"] != "PASS" or any(sha(root/relative) != seal["output_sha256"][Path(relative).name]
            for relative in (SCORES,CONTACT,GATES,CONTRIBUTIONS)):
        raise ValueError("Figure input scoring is incomplete or changed")
    if sha(root/AUDIT) != seal["provenance_table_sha256"]:
        raise ValueError("The provenance table differs from the scoring input")
    keep=lambda path:[r for r in tab(path) if relevant(r,cfg)]
    parent_scores = root.parent/cfg["baseline_version"]/BASE_SCORES
    base=keyed(keep(parent_scores),("method","frame_id"))
    p0=keyed(keep(root/AUDIT),("method","frame_id"))
    scores=keyed(keep(root/SCORES),("method","frame_id","arm"))
    contact=keep(root/CONTACT)
    gate_rows=keep(root/GATES)
    contributions=tab(root/CONTRIBUTIONS)
    runtime={}
    with (root/RUN).open(encoding="utf-8") as stream:
        for line in stream:
            row=json.loads(line)
            if relevant(row,cfg):
                runtime[(row["method"],row["frame_id"])]=row
    if not (len(base)==len(runtime)==len(p0)==2026 and len(scores)==10130 and len(contact)==130):
        raise ValueError("Roster mismatch in CONTACT figure inputs")
    tasks=[
        ("F01_region_source_provenance","Origin of missing visible pixels and independent classification",provenance_figure,
            (root,cfg,base,p0,runtime),[parent_scores,root/AUDIT,root/AUDIT_SEAL,root/REGION_PROTOCOL,root/RUN]),
        ("F02_archived_mask_recovery","Sealed wrist images, base prediction, current recovery support and offline error",mask_figure,
            (root,cfg,base,runtime,scores),[parent_scores,root/SCORES,root/RUN]),
        ("F03_region_recovery_contributions","Recovery opportunities and recovered pixel occurrences by source",contributions_figure,
            (contributions,cfg),[root/CONTRIBUTIONS,root/AUDIT]),
        ("F04_contact_recovery_timeline","Contact exposure timeline for IoU, TP, FP and FN",contact_figure,
            (contact,cfg),[root/CONTACT]),
        ("F05_gate_delivery_comparison","Frozen quality gates, IoU qualification and qualified co-observation",gates_figure,
            (gate_rows,contact,cfg),[root/GATES,root/CONTACT]),
    ]
    figures=[]
    for name,desc,draw,args,paths in tasks:
        fig,payload=draw(*args)
        figures.append(save_figure(fig,payload,name,desc,[*paths,root/EVAL_SEAL],root,cfg,out))
    manifest={"figure_count":len(figures),"render_scope":cfg["scope"],"path_base":"figures",
              "script":ref(Path(__file__).resolve(),root.parent),"configuration":ref(root/CONFIG,root.parent),
              "environment":{"python":platform.python_version(),"matplotlib":matplotlib.__version__,"numpy":np.__version__},
              "new_mujoco_steps":0,"new_rgbd_renders":0,"new_yolo_inference":0,"figures":figures}
    with (out/"figure_manifest.json").open("x",encoding="utf-8") as stream:
        json.dump(manifest,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write("\n")
    print(f"PASS {len(figures)} archived-data figure groups")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    cli.add_argument("--output",type=Path)
    args=cli.parse_args()
    root=args.root.resolve(strict=True)
    main(root,(args.output or root/"figures").resolve())
