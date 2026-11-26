"""Render traceable Motion 01 figures using archived pixels and sealed scores."""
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
import numpy as np


CONFIG = "configs/motion_figure_protocol.json"
SCORES = "results/causal_replay_per_frame.csv"
CONTACT = "results/contact_13_frames_comparison.csv"
FIXED = "results/fixed_pool_motion_comparison.csv"
MATCHES = "results/context_veto_by_match.csv"
TRANSITIONS = "results/good964_bad49_transition.csv"
GATES = "results/gate_metrics_by_sequence.csv"
BASE_MOTION = "predictions/motion_baseline/CONTACT__nominal/motion_matches.jsonl"
NEW_MOTION = "predictions/causal/CONTACT__nominal/motion_matches.jsonl"
BASELINE = "#536476"
FIXPOOL = "#A75C1A"
VETO = "#9F3651"
CAUSAL = "#00767D"
PASS = "#148078"
BAD = "#D78662"
MISSING = "#8A95A3"
UNKNOWN = "#D8DDE4"
PALE = "#EDF4F3"
BACKGROUND = "#F3F5F9"
STATUSES = ("GOOD", "BAD", "NO_CANDIDATE", "UNSCORED")
POLICIES = ("baseline_Q1", "baseline_Q2", "causal_Q1", "causal_Q2")
POLICY_LABELS = ("Baseline + Q1", "Baseline + Q2", "Veto + Q1", "Veto + Q2")
METHODS = ("V1", "V2")
EMPTY = ("", "-", "None", "null", None)
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.labelcolor": "#273648", "text.color": "#223045",
    "legend.labelcolor": "#223045", "pdf.fonttype": 42,
    "savefig.facecolor": "white", "figure.facecolor": "white",
})


def csv_stream(path):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        yield from csv.DictReader(handle)


def tab(path):
    return list(csv_stream(path))


def motion_index(path, cfg):
    entries = {}
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            r = json.loads(line)
            if r["sequence"] == cfg["sequence"] and r["observation_branch"] == cfg["branch"]:
                key = r["method"], r["frame_id"]
                if key in entries:
                    raise ValueError(f"Repeated fit row in {path}")
                entries[key] = fit_summary(r)
    if len(entries) != 2 * (cfg["last_frame_id"] + 1):
        raise ValueError(f"Incomplete CONTACT fit ledger in {path}")
    return entries


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def ref(path, versions):
    return {"relative_to_versions_root": path.relative_to(versions).as_posix(), "sha256": sha(path)}


def number(value):
    return float(value) if value not in EMPTY else None


def nums(rows, key):
    return np.asarray([number(row[key]) for row in rows], dtype=float)


def flag(value):
    return str(value).lower() in {"1", "true", "yes"}


def series(rows, config):
    result = {}
    for row in rows:
        if row.get("sequence", config["sequence"]) != config["sequence"] or \
                row.get("branch", config["branch"]) != config["branch"]:
            continue
        key = row["method"], int(row["frame_id"])
        if key in result:
            raise ValueError("Repeated frame and method in score or evidence table")
        result[key] = row
    return result


def linked(row):
    """Preserve archive exposure, image and raster identities used for plots."""
    fields = ("sequence", "branch", "method", "frame_uid", "frame_id", "source_time_s",
              "physical_source_group_id", "rollout_id", "rgb_path", "rgb_sha256",
              "old_mask_path", "old_mask_sha256", "new_mask_path", "new_mask_sha256",
              "truth_path", "truth_sha256")
    return {key: row.get(key) for key in fields}


def head(fig, title, caption, cfg):
    fig.text(.086, .968, title, fontsize=20, fontweight="bold", va="top")
    fig.text(.087, .925, f"{cfg['scope']} · {caption}", fontsize=9.3,
             color="#506071", va="top")


def fit_summary(row):
    record = row.get("fit") or {}
    transform = row.get("transform") or {}
    c = transform.get("C_anchor_to_current")
    det = float(np.linalg.det(np.asarray(c)[:2, :2])) if c is not None else None
    accepted = record.get("accepted_inlier_count")
    return {
        "pool_count": record.get("pool_count"),
        "retained_count": record.get("retained_count"),
        "fit_inliers": accepted,
        "cumulative_area_factor": det,
        "cumulative_scale": np.sqrt(det).item() if det is not None and det >= 0 else None,
        "anchor_id": row.get("detector_anchor_frame_id"),
        "reference_id": row.get("reference_frame_id"),
        "appearance_reference_id": row.get("appearance_reference_frame_id"),
    }


def timeline(scores, fixed, baseline, candidate, cfg):
    """Compare coverage, support and cumulative scale along the archived input clock."""
    start,end = cfg["last_detector_anchor_frame_id"],cfg["last_frame_id"]
    bad,contact = cfg["first_remaining_bad_frame_id"],cfg["first_contact_frame_id"]
    fig,axes = plt.subplots(4,2,figsize=(11.7,8.4),sharex="col",
                            gridspec_kw={"height_ratios":[1,1.05,1,1]})
    fig.subplots_adjust(top=.863,bottom=.09,left=.085,right=.98,hspace=.19,wspace=.16)
    head(fig,"Motion estimation after the last detector anchor",
         f"CONTACT f{start}–{end}; repeated exposures within one archived physical rollout",cfg)
    panels = {}
    for column,method in enumerate(METHODS):
        rows = [scores[method,f] for f in range(start,end+1)]
        times = nums(rows,"source_time_s")
        base = [baseline[method,f] for f in range(start,end+1)]
        new = [candidate[method,f] for f in range(start,end+1)]
        a0a1 = [fixed.get((method,f),{}) for f in range(start,end+1)]
        ax = axes[:,column]
        ax[0].set_title(method,fontweight="bold",pad=4)
        for q in ax:
            q.axvspan(times[bad-start],times[-1],color=BACKGROUND,lw=0,zorder=0)
            q.axvspan(times[contact-start],times[-1],color=PALE,lw=0,zorder=0)
            q.grid(axis="y",color="#E3E9EC",linewidth=.55)
        ax[0].axhline(cfg["diagnostic_iou_min"],color="#955040",lw=.75,ls=":")
        for prefix,color,label in (("old",BASELINE,"Baseline"),("new",CAUSAL,"Context veto")):
            ax[0].plot(times,nums(rows,prefix+"_iou"),color=color,lw=1.25,label=label)
            ax[1].plot(times,nums(rows,prefix+"_fp_px"),color=color,lw=1.1)
            ax[1].plot(times,nums(rows,prefix+"_fn_px"),color=color,ls="--",lw=1.1)
        ax[2].plot(times,nums(base,"pool_count"),color=BASELINE,lw=.85)
        ax[2].plot(times,nums(new,"pool_count"),color=CAUSAL,lw=.85)
        ax[2].plot(times,nums(new,"retained_count"),color=CAUSAL,lw=.85,ls="--")
        ax[3].plot(times,nums(base,"cumulative_scale"),color=BASELINE,lw=1.25)
        ax[3].plot(times,nums(new,"cumulative_scale"),color=CAUSAL,lw=1.25)
        ax[3].set_xlabel("Archived exposure time (simulation s)")
        ax[0].set_ylim(0,1.03)
        panels[method] = [
            {"exposure":linked(row),
             "coverage":{key:number(row.get(key)) for key in ("old_iou","new_iou","fixed_iou",
                "old_fp_px","new_fp_px","old_fn_px","new_fn_px","old_area_px","new_area_px")},
             "baseline_fit":raw,"new_fit":filtered,
             "fixed_pool":{k:number(a.get(k)) for k in ("n_pool","n_retained")}}
            for row,raw,filtered,a in zip(rows,base,new,a0a1)
        ]
    for axis,label in zip(axes[:,0],("Visible IoU","Error pixels\nFP solid · FN dashed",
                                     "Pre-fit points\nretained dashed","Cumulative scale")):
        axis.set_ylabel(label)
    fig.legend([Line2D([],[],color=BASELINE),Line2D([],[],color=CAUSAL),
                Patch(facecolor=BACKGROUND),Patch(facecolor=PALE)],
               ["Baseline","Context veto",f"Baseline bad cohort starts f{bad}",
                f"Contact exposures start f{contact}"],loc="lower center",
               bbox_to_anchor=(.53,.015),ncol=4,frameon=False,fontsize=8.4)
    return fig,{"ordered_exposures":panels,"intervals":{"anchor":start,"first_bad":bad,
                 "first_contact_exposure":contact,"last_exposure":end}}


def archived_asset(versions, row, prefix):
    claim = {"path":row[prefix+"_path"],"sha256":row[prefix+"_sha256"]}
    file = (versions/claim["path"]).resolve(strict=True)
    if versions not in file.parents or sha(file) != claim["sha256"]:
        raise ValueError(f"Invalid archived asset identity: {file}")
    return file, claim


def channel(row, key):
    value = row.get(key)
    return json.loads(value) if isinstance(value,str) and value not in EMPTY else None


def select_points(rows, predicate, side):
    selected = [r for r in rows if predicate(r)]
    return np.asarray([[float(r[side+"_x"]),float(r[side+"_y"])] for r in selected],
                      dtype=float).reshape(-1,2)


def points_panel(ax, image, visible, points, side, overlay=None):
    ax.imshow(image,interpolation="nearest")
    if visible.shape != image.shape[:2]:
        raise ValueError("Visible-target evaluation mask and RGB shape differ")
    if visible.any() and not visible.all():
        ax.contour(visible,levels=[.5],colors=["#ADDF91"],linewidths=.75,linestyles="--")
    for kept,st,color in ((True,"o","#49E2DD"),(False,"x","#FF7894")):
        pts = select_points(points,lambda r: flag(r["kept"]) == kept,side)
        if kept:
            ax.scatter(*pts.T,s=14,marker=st,edgecolors=color,facecolors="none",linewidths=.95)
        else:
            ax.scatter(*pts.T,s=19,marker=st,color=color,linewidths=1.2)
    if overlay is not None:
        fit, field = overlay
        if fit is not None:
            a=np.asarray(fit,dtype=float)
            pts_src=select_points(points,lambda r: flag(r[field]),"old")
            pts=pts_src @ a[:2,:2].T + a[:2,2]
            ax.scatter(*pts.T,s=29,marker="+",color="#FEE168",linewidths=.8)
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)


def point_panels(root, scores, matches, fixed, cfg):
    opts=cfg["fixed_pool_pair_display"]
    method=opts["method"]
    displays=opts["current_frame_ids"]
    targets={n:[] for n in displays}
    for r in matches:
        n=int(r["frame_id"])
        if r["method"]==method and n in targets and r["sequence"]==cfg["sequence"] and r["branch"]==cfg["branch"]:
            targets[n].append(r)
    fig,axes=plt.subplots(len(displays),3,figsize=(11.7,8.9))
    fig.subplots_adjust(top=.865,bottom=.08,left=.086,right=.982,hspace=.24,wspace=.075)
    head(fig,"Fixed correspondence pool and paired fits",
         f"CONTACT {method}, three frame pairs selected before new masks were scored",cfg)
    data={}
    for i, n in enumerate(displays):
        current= scores[method,n]
        pair=fixed[method,n]
        points=sorted(targets[n],key=lambda r:int(r["match_id"]))
        if len(points) != int(pair["n_pool"]):
            raise ValueError(f"Fixed pool point roster mismatch at {method}/{n}")
        ref_id=int(pair["reference_frame_id"])
        previous=scores[method,ref_id]
        old_rgb,srcref=archived_asset(root.parent,previous,"rgb")
        new_rgb,dstref=archived_asset(root.parent,current,"rgb")
        old_visible,srctruth=archived_asset(root.parent,previous,"truth")
        new_visible,dsttruth=archived_asset(root.parent,current,"truth")
        frame_ref,frame_now=plt.imread(old_rgb),plt.imread(new_rgb)
        source_visible=np.load(old_visible,allow_pickle=False).astype(bool)
        target_visible=np.load(new_visible,allow_pickle=False).astype(bool)
        a0=channel(pair,"a0_affine_json")
        a1=channel(pair,"a1_affine_json")
        old_points=select_points(points,lambda r: True,"old")
        new_points=select_points(points,lambda r: True,"new")
        if len(old_points):
            margin=opts["context_pad_px"]
            pmin,pmax=np.vstack((old_points,new_points)).min(axis=0),np.vstack((old_points,new_points)).max(axis=0)
            x0,y0=np.maximum(pmin-margin,0)
            x1,y1=np.minimum(pmax+margin,np.array(frame_now.shape[1::-1])-1)
        else:
            y1,x1=frame_now.shape[:2]
            y0=x0=0.
        axes[i,0].set_title(f"Reference f{ref_id}  ·  {len(points)} matches",fontsize=9.3)
        kept=sum(flag(r["kept"]) for r in points)
        for j,(image,visible,side,fit,field) in enumerate(((frame_ref,source_visible,"old",None,None),
                                                    (frame_now,target_visible,"new",a0,"a0_inlier"),
                                                    (frame_now,target_visible,"new",a1,"a1_inlier"))):
            a=axes[i,j]
            points_panel(a,image,visible,points,side,(fit,field) if field else None)
            a.set_xlim(x0,x1)
            a.set_ylim(y1,y0)
        for j,label in ((1,"A0 · original pool"),(2,f"A1 · {kept} retained")):
            status="fit unavailable" if (a0,a1)[j-1] is None else f"{sum(flag(r[f'a{j-1}_inlier']) for r in points)} inliers"
            axes[i,j].set_title(f"Current f{n}  ·  {label}  ·  {status}",fontsize=9.15)
        data[str(n)]={"method":method,"reference":linked(previous),"current":linked(current),
            "reference_rgb":srcref,"current_rgb":dstref,"reference_visible_truth":srctruth,
            "current_visible_truth":dsttruth,"visible_truth_scope":"offline evaluation only",
            "viewport_xyxy":[x0,y0,x1,y1],
            "A0_forward_pixel_affine":a0,"A1_forward_pixel_affine":a1,
            "pool_frame_summary":pair,"all_prefit_correspondences":points}
    fig.legend([Line2D([],[],marker="o",mfc="none",color="#16818B",ls="none"),
                Line2D([],[],marker="x",color=VETO,ls="none"),
                Line2D([],[],marker="+",color="#9E6A07",ls="none"),
                Line2D([],[],color="#72995B",ls="--")],
               ["Retained pre-fit point","Context veto","Inlier projected by this fit",
                "Visible target outline (offline evaluation)"],
               loc="lower center",bbox_to_anchor=(.55,.019),ncol=4,frameon=False,fontsize=8.4)
    return fig,data


def contact_outcomes(scores, contact, cfg):
    start,end = cfg["first_remaining_bad_frame_id"],cfg["last_frame_id"]
    first_contact = cfg["first_contact_frame_id"]
    fig,axes=plt.subplots(2,2,figsize=(11.7,7),gridspec_kw={"height_ratios":[1.12,1]})
    fig.subplots_adjust(top=.86,bottom=.17,left=.094,right=.976,hspace=.34,wspace=.21)
    head(fig,"Residual cohort and contact exposure quality",
         "Baseline-defined 49-frame residual cohort and its 13 contact exposures",cfg)
    data={}
    for j,method in enumerate(METHODS):
        group=[scores[method,f] for f in range(start,end+1)]
        contact_rows=[contact[method,f] for f in range(first_contact,end+1)]
        x=np.asarray(range(start,end+1))
        a,b=axes[:,j]
        a.set_title(method,fontsize=12,fontweight="bold")
        a.axvspan(first_contact-.5,end+.5,color=PALE,lw=0)
        a.axhline(cfg["diagnostic_iou_min"],ls=":",lw=1,color="#955040")
        for prefix,color,label in (("old",BASELINE,"Baseline"),("fixed",FIXPOOL,"Fixed pool"),("new",CAUSAL,"Causal context veto")):
            y=nums(group,prefix+"_iou")
            a.plot(x,y,color=color,lw=1.2,ls="--" if prefix=="fixed" else "-",marker=".",markersize=3,label=label)
            missing=~np.isfinite(y)
            if missing.any():
                a.scatter(x[missing],np.full(missing.sum(),.007),marker="x",color=color,s=12)
        available=np.concatenate([nums(group,k) for k in ("old_iou","fixed_iou","new_iou")])
        if np.isfinite(available).all():
            a.set_ylim(max(0,min(.46,available.min()-.035)),min(1.02,max(.55,available.max()+.035)))
        else:
            a.set_ylim(-.016,1.02)
        a.set_xlim(start-.5,end+.5)
        a.set_xlabel("Original exposure ID")
        for axis in (a,b):
            axis.grid(axis="y",color="#E3E9EC",linewidth=.6)
        c=np.arange(first_contact,end+1)
        w=.35
        fp=nums(contact_rows,"new_fp_px")-nums(contact_rows,"old_fp_px")
        fn=nums(contact_rows,"new_fn_px")-nums(contact_rows,"old_fn_px")
        b.bar(c-w/2,fp,width=w,color="#A5545D",label="Δ false positives")
        b.bar(c+w/2,fn,width=w,color="#687DA7",label="Δ false negatives")
        missing=~(np.isfinite(fp)&np.isfinite(fn))
        if missing.any():
            b.scatter(c[missing],np.zeros(missing.sum()),marker="x",color=CAUSAL,s=17)
        b.axhline(0,color="#536476",lw=.7)
        b.set_xticks(c[::2])
        b.set_xlabel("Contact-only exposure ID")
        data[method]={"bad49_exposures":[{"exposure":linked(r),
            **{k:number(r.get(k)) for k in ("old_iou","fixed_iou","new_iou")},
            "new_Q1":r["new_q1_state"],"new_Q2":r["new_q2_state"]} for r in group],
            "contact13_rows":contact_rows}
    axes[0,0].set_ylabel("Visible-mask IoU")
    axes[1,0].set_ylabel("Causal vs. baseline (pixels)")
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="lower center",
               bbox_to_anchor=(.55,.052),ncol=3,frameon=False,fontsize=8.5)
    fig.legend(*axes[1,0].get_legend_handles_labels(),loc="lower center",
               bbox_to_anchor=(.55,.014),ncol=2,frameon=False,fontsize=8.5)
    return fig,data


def regressions(scores, contact, trans, gates, cfg):
    ledger=[r for r in trans if r["sequence"]==cfg["sequence"] and r["branch"]==cfg["branch"]]
    summary=[r for r in gates if r["sequence"]==cfg["sequence"] and r["branch"]==cfg["branch"] and r["policy"] in POLICIES]
    index={(r["method"],r["policy"]):r for r in summary}
    fig,axes=plt.subplots(2,2,figsize=(11.7,7.2),
                         gridspec_kw={"height_ratios":[1,1.16],"width_ratios":[1.12,1]})
    fig.subplots_adjust(top=.85,bottom=.11,left=.17,right=.972,hspace=.46,wspace=.31)
    head(fig,"Baseline-cohort retention and visual delivery",
         "Candidate quality and gate decisions are different outcomes",cfg)
    cohort_specs=[(m,k) for m in METHODS for k in ("GOOD","BAD")]
    left=axes[0,0]
    offsets=np.zeros(len(cohort_specs))
    for k,color,name in zip(STATUSES,(PASS,BAD,MISSING,UNKNOWN),
                            ("IoU-qualified","IoU < 0.50","No candidate","Unscored")):
        counts=[sum(int(r["exposures"]) for r in ledger if r["method"]==m
                    and r["old_label"]==b and r["new_label"]==k) for m,b in cohort_specs]
        sizes=np.array([counts[i] / cfg["baseline_fixed_cohorts"][b]
                        for i,(_,b) in enumerate(cohort_specs)])
        bars=left.barh(range(len(counts)),sizes,left=offsets,color=color,label=name,height=.62)
        for bar,count,s in zip(bars,counts,sizes):
            if count and s>.11:
                left.text(bar.get_x()+bar.get_width()/2,bar.get_y()+bar.get_height()/2,
                          str(count),fontsize=8,ha="center",va="center",
                          color="white" if k in {"GOOD","NO_CANDIDATE"} else "#3C2423")
        offsets+=sizes
    if not np.allclose(offsets,1):
        raise ValueError("Original 964/49 cohort does not reconcile")
    left.set_xlim(0,1)
    left.set_xticks([0,.25,.5,.75,1],["0%","25%","50%","75%","100%"])
    left.set_yticks(range(len(cohort_specs)),
        [f"{m} · {'964 qualified' if k=='GOOD' else '49 sub-threshold'}" for m,k in cohort_specs],fontsize=8)
    left.invert_yaxis()
    left.set_title("Prior-cohort exposure outcomes",fontsize=10,fontweight="bold")
    right=axes[0,1]
    count_by_method={}
    for j,method in enumerate(METHODS):
        x=np.arange(len(POLICIES))+(j-.5)*.31
        counts=[]
        for name in POLICIES:
            causal=name.startswith("causal")
            gate=f"{'new' if causal else 'old'}_{name[-2:].lower()}_state"
            iou="new_iou" if causal else "old_iou"
            rs=[contact[method,n] for n in range(cfg["first_contact_frame_id"],cfg["last_frame_id"]+1)]
            accepted=sum(r[gate]=="VALID" for r in rs)
            good=sum(r[gate]=="VALID" and r[iou] not in EMPTY and float(r[iou])>=cfg["diagnostic_iou_min"] for r in rs)
            counts.append({"policy":name,"accepted_candidates":accepted,"accepted_AND_IoU_qualified":good})
        count_by_method[method]=counts
        right.bar(x,[r["accepted_candidates"] for r in counts],width=.28,
                  edgecolor=CAUSAL if j else BASELINE,facecolor="white",lw=1.1,hatch="//" if j else None)
        right.bar(x,[r["accepted_AND_IoU_qualified"] for r in counts],width=.22,
                  color=PASS,alpha=.78)
    right.set_ylim(0,15.4)
    right.set_xticks(range(len(POLICIES)),["Base Q1","Base Q2","Veto Q1","Veto Q2"],fontsize=8)
    right.set_ylabel("Contact exposures")
    right.set_title("Contact candidate delivery",fontsize=10,fontweight="bold")
    right.text(.01,.98,"V1 plain · V2 hatched",transform=right.transAxes,va="top",fontsize=8)
    for j,m in enumerate(METHODS):
        ax=axes[1,j]
        t=[index[m,p] for p in POLICIES]
        good=np.asarray([int(x["good_accept"]) for x in t])
        accepted=np.asarray([int(x["valid"]) for x in t])
        ax.barh(range(len(t)),accepted,color="white",edgecolor=BASELINE,lw=1.05,height=.75)
        ax.barh(range(len(t)),good,color=PASS,height=.58)
        for i,(g,a) in enumerate(zip(good,accepted)):
            ax.text(max(g-15,8),i,f"{g}",va="center",ha="right" if g else "left",
                    color="white" if g else "#2A3B4C",fontsize=8)
            ax.text(a+10,i,str(a),va="center",ha="left",fontsize=8)
        ax.set_xlim(0,1100)
        ax.set_yticks(range(len(POLICIES)),POLICY_LABELS,fontsize=8)
        ax.invert_yaxis()
        ax.grid(axis="x",color="#E3E9EC",lw=.55)
        ax.set_xlabel("Whole-rollout unique exposures")
        ax.set_title(f"{m} gate delivery",fontsize=10,fontweight="bold")
    fig.legend(handles=[Patch(facecolor=PASS,label="Accepted AND IoU-qualified candidates"),
                        Patch(facecolor="white",edgecolor=BASELINE,label="Accepted candidates")],
               loc="lower center",bbox_to_anchor=(.56,.011),ncol=2,frameon=False)
    left.legend(loc="lower left",bbox_to_anchor=(-.01,-.36),ncol=2,frameon=False,fontsize=7.5)
    return fig,{"reference_cohort_transitions":ledger,"gate_metrics":summary,
                "contact_delivery":count_by_method,"exposure_lineage":[linked(r) for r in scores.values()]}


def output(fig,payload,slug,description,inputs,root,out,cfg):
    assets=[]
    for ext,folder in (("png","thesis_png"),("pdf","thesis_pdf")):
        path=out/folder/(slug+"."+ext)
        path.parent.mkdir(parents=True,exist_ok=True)
        meta={"Title":description}
        if ext=="pdf":
            meta.update(CreationDate=None,ModDate=None,Creator="SIM-VT-MOTION-01")
        if path.exists():
            raise FileExistsError(path)
        fig.savefig(path,dpi=cfg["dpi"],metadata=meta)
        assets.append({"path":path.relative_to(out).as_posix(),"sha256":sha(path),"bytes":path.stat().st_size})
    plt.close(fig)
    path=out/"source_data"/(slug+".json")
    path.parent.mkdir(parents=True,exist_ok=True)
    source_refs=[ref(root/p,root.parent) for p in inputs]
    numerical={"figure":slug,"description":description,"scope":cfg["scope"],"version":root.name,
               "baseline_version":cfg["baseline"],"contact_version":cfg["contact"],
               "inputs":source_refs,"script":ref(Path(__file__).resolve(),root.parent),
               "configuration":ref(root/CONFIG,root.parent),"data":payload}
    with path.open("x",encoding="utf-8") as stream:
        json.dump(numerical,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write("\n")
    assets.append({"path":path.relative_to(out).as_posix(),"sha256":sha(path),"bytes":path.stat().st_size})
    return {"figure":slug,"description":description,"input_refs":source_refs,"artifacts":assets}


def main(root,out):
    if root not in out.parents:
        raise ValueError("Output must be contained in the research version")
    cfg=json.loads((root/CONFIG).read_bytes())
    score=series(tab(root/SCORES),cfg)
    contact=series(tab(root/CONTACT),cfg)
    fixed=series(tab(root/FIXED),cfg)
    if len(score)!=2026 or len(contact)!=26:
        raise ValueError("Incomplete paired CONTACT scores")
    base=motion_index(root/BASE_MOTION,cfg)
    new=motion_index(root/NEW_MOTION,cfg)
    matches=csv_stream(root/MATCHES)
    task=(
        (timeline(score,fixed,base,new,cfg),"F01_anchor_to_contact_motion","Anchor-to-contact IoU, coverage, correspondence support and cumulative motion", [SCORES,FIXED,BASE_MOTION,NEW_MOTION]),
        (point_panels(root,score,matches,fixed,cfg),"F02_fixed_pool_correspondences","Archived image pairs, retained and removed points, and both original-model fits", [SCORES,MATCHES,FIXED]),
        (contact_outcomes(score,contact,cfg),"F03_residual_and_contact_quality","Paired 49-exposure residual cohort, 13 contact exposures, FP and FN", [SCORES,CONTACT,FIXED]),
        (regressions(score,contact,tab(root/TRANSITIONS),tab(root/GATES),cfg),"F04_cohort_and_quality_delivery","Baseline 964/49 cohort transitions and frozen gate delivery", [SCORES,CONTACT,TRANSITIONS,GATES]),
    )
    figures=[output(fig,num,name,desc,paths,root,out,cfg) for ((fig,num),name,desc,paths) in task]
    manifest={"figure_count":len(figures),"render_scope":cfg["scope"],"path_base":"figures",
              "script":ref(Path(__file__).resolve(),root.parent),"configuration":ref(root/CONFIG,root.parent),
              "environment":{"python":platform.python_version(),"matplotlib":matplotlib.__version__,"numpy":np.__version__},
              "new_mujoco_steps":0,"new_rgbd_renders":0,"new_yolo_inference":0,"figures":figures}
    with (out/"figure_manifest.json").open("x",encoding="utf-8") as handle:
        json.dump(manifest,handle,ensure_ascii=False,indent=2,allow_nan=False)
        handle.write("\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    main(root,(args.output or root/"figures").resolve())
