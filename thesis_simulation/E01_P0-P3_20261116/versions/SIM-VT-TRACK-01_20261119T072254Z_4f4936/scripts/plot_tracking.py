"""Make four sealed, data-backed offline tracking figures and their numeric sources."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-E03-B-VT-01_20261119T024013Z_06829a")
MAIN = "view_contact_01"
DT = .002
COLORS = {"V0":"#977642","V1":"#156b9d","V2":"#16735a"}
CONTACT = "#9e382b"
TOUCH = "#713c7c"
DARK = "#27313b"
GRAY = "#988f89"
DISPLAY = {"V0":"V0 · held YOLO", "V1":"V1 · RGB", "V2":"V2 · RGB-D"}

plt.rcParams.update({
    "font.family":"DejaVu Sans", "font.size":9,
    "axes.spines.top":False, "axes.spines.right":False, "axes.labelcolor":DARK,
    "xtick.color":DARK, "ytick.color":DARK, "text.color":DARK,
    "axes.titleweight":"bold", "axes.titlelocation":"left",
    "axes.linewidth":.8, "grid.alpha":.22, "grid.color":"#838994",
    "pdf.fonttype":42, "savefig.facecolor":"white",
})


def read_jsonl(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(s) for s in f if s.strip()]


def read_csv(path):
    with path.open(encoding="utf-8",newline="") as f:
        return list(csv.DictReader(f))


def digest(path):
    h=sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(1<<20),b""):
            h.update(b)
    return h.hexdigest()


def number(value):
    if value in (None,"","null","None"):
        return np.nan
    return float(value)


def yes(value):
    return value is True or str(value).strip().lower() in {"true","1","1.0"}


def kind(value):
    return str(value).split()[0].split("_")[0]


def exact_time(row, field="source_step"):
    return int(row[field])*DT


def check(condition, message):
    if not condition:
        raise ValueError(message)


def readable(path, base):
    try:
        return path.relative_to(base).as_posix()
    except ValueError:
        return str(path)


def csv_out(path, rows):
    columns=list(dict.fromkeys(k for r in rows for k in r.keys()))
    check(columns,f"No numerical source rows for {path}")
    with path.open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=columns)
        w.writeheader()
        w.writerows(rows)


def title(fig, main, detail):
    fig.text(.065,.975,main,fontsize=15.5,fontweight="bold",va="top")
    fig.text(.065,.928,detail,fontsize=8.5,va="top",color="#465260")


class Outputs:
    def __init__(self,root,out,seal):
        self.root,self.out,self.seal=root,out,seal
        self.path=out/"figures"
        for name in ("thesis_png","thesis_pdf","numerical_sources"):
            (self.path/name).mkdir(parents=True,exist_ok=True)
        self.records=[]

    def export(self,name,fig,rows,sources,scope):
        opts={
          "png":self.path/"thesis_png"/(name+".png"),
          "pdf":self.path/"thesis_pdf"/(name+".pdf"),
          "numbers":self.path/"numerical_sources"/(name+".csv"),
        }
        check(not any(p.exists() for p in opts.values()),"Output already exists for "+name)
        csv_out(opts["numbers"],rows)
        fig.savefig(opts["png"],dpi=300)
        fig.savefig(opts["pdf"],metadata={"Title":name,"CreationDate":None,"ModDate":None})
        self.records.append({
            "figure":name,"scope":scope,
            "artifacts":{k:{"path":readable(p,self.out),"sha256":digest(p)} for k,p in opts.items()},
            "source_paths_and_sha256":[{"path":readable(p,self.root),"sha256":digest(p)}
                                       for p in dict.fromkeys((self.seal,*sources))],
        })
        plt.close(fig)

    def finish(self):
        target=self.path/"figure_manifest.json"
        with target.open("x",encoding="utf-8") as f:
            json.dump({"generator":readable(Path(__file__).resolve(),self.root),
                       "generator_sha256":digest(Path(__file__).resolve()),
                       "scope":"offline archive. Predictions are sealed before reading independent supervision.",
                       "figures":self.records},f,ensure_ascii=False,indent=2)
            f.write("\n")


def marks(ax,contact,touch,annotate=False):
    ax.axvline(contact,color=CONTACT,ls="--",lw=1.05,zorder=1)
    ax.axvline(touch,color=TOUCH,ls=":",lw=1.1,zorder=1)
    if annotate:
        ax.text(contact-.035,.98,"first contact",transform=ax.get_xaxis_transform(),
                ha="right",va="top",fontsize=7.2,color=CONTACT)
        ax.text(touch+.05,.98,"first nonzero tactile delivery",transform=ax.get_xaxis_transform(),
                ha="left",va="top",fontsize=7.2,color=TOUCH)


def by_method(rows, name):
    return sorted((r for r in rows if kind(r["method"])==name),
                  key=lambda r:int(r["source_step"] if "source_step" in r else r["decision_step"]))


def gallery_selection(frames, anchor, contact, touch, metrics):
    end=exact_time(frames[-1])
    def nearest(target,allowed=lambda x:True):
        available=[r for r in frames if allowed(exact_time(r))]
        if not available:
            return None
        return min(available,key=lambda r:abs(exact_time(r)-target))

    highlights = {}
    def add(row, label,rank):
        if row is None:
            return
        fid=int(row["frame_id"])
        item=highlights.setdefault(fid,{"frame":row,"labels":[],"rank":rank})
        item["labels"].append(label)
        item["rank"]=min(item["rank"],rank)

    add(frames[0],"last YOLO",0)
    for method in ("V1","V2"):
        series=by_method(metrics,method)
        updated=next((r for r in series if exact_time(r)>anchor and yes(r["tracker_valid"])
                      and yes(r.get("is_new_observation"))),None)
        if updated is not None:
            add(nearest(exact_time(updated)),method+" update",1)
        retired=next((r for r in series if exact_time(r)>anchor and not yes(r["tracker_valid"])),None)
        if retired is not None:
            add(nearest(exact_time(retired)),method+" first rejection",1)
    add(nearest(contact,lambda t:t<contact),"last pre-contact",0)
    add(nearest(touch), "near tactile onset",0)
    add(nearest(contact,lambda t:t>=contact),"first post-contact exposure",1)
    add(frames[-1],"last exposure",0)

    # Fixed uniform time targets provide chronological coverage between
    # required evidence landmarks. They do not depend on prediction quality.
    for target in np.linspace(anchor,end,11)[1:-1]:
        add(nearest(target),"",3)
    if len(highlights)>12:
        ranked=sorted(highlights.items(),key=lambda v:(v[1]["rank"],v[0]))
        highlights=dict(ranked[:12])
    return dict(sorted(highlights.items()))


def fig_gallery(out,frames,metrics,anchor,contact,touch,sources):
    selected=gallery_selection(frames,anchor,contact,touch,metrics)
    fig=plt.figure(figsize=(11.4,8.4))
    gs=fig.add_gridspec(4,4,left=.065,right=.985,bottom=.09,top=.887,wspace=.10,
                        hspace=.20,height_ratios=[1,1,1,.21])
    title(fig,"Original wrist RGB sequence around physical contact",
          "The strip shows every eligible exposure. Panels show timestamped, unaltered RGB examples.")
    input_paths=[]
    for Ax,(fid,item) in zip((fig.add_subplot(gs[r,c]) for r in range(3) for c in range(4)),selected.items()):
        row=item["frame"]
        image=out.root/row["rgb"]
        input_paths.append(image)
        Ax.imshow(plt.imread(image))
        Ax.axis("off")
        b=exact_time(row)
        labels=[s for s in item["labels"] if s]
        caption=" / ".join(labels) if labels else ""
        Ax.set_title(f"Frame {fid}  ·  {b:.3f} s" + ("\n"+caption if caption else ""),
                     fontsize=7.2,fontweight="normal",color=(CONTACT if b>=contact else DARK),pad=3)
    strip=fig.add_subplot(gs[3,:])
    times=[exact_time(r) for r in frames]
    strip.vlines(times,.21,.75,lw=.70,color="#53626e")
    strip.scatter([exact_time(v["frame"]) for v in selected.values()],
                  np.full(len(selected),.82),s=10,color=COLORS["V1"],zorder=3,label="shown exposure")
    marks(strip,contact,touch)
    strip.set_ylim(.04,1.05)
    strip.set_xlim(anchor-.04,times[-1]+.045)
    strip.set_yticks([])
    strip.set_xlabel("MuJoCo simulation time (s)")
    strip.legend(loc="upper left",bbox_to_anchor=(0,1.29),frameon=False,fontsize=7)
    metric={int(r["frame_id"]):r for r in by_method(metrics,"V1")}
    numeric=[]
    for row in frames:
        fid=int(row["frame_id"])
        numeric.append({"frame_id":fid,"source_step":row["source_step"],"source_time_s":exact_time(row),
                        "delivery_step":row["delivery_step"],"detector_status":row.get("nominal_detection_status",row.get("detection_status")),
                        "event_only":row.get("archive_event_only"),"included_panel":fid in selected,
                        "panel_reason":" | ".join(s for s in selected.get(fid,{}).get("labels",[]) if s),
                        "V1_frame_status":metric.get(fid,{}).get("visual_quality_status"),
                        "rgb":row["rgb"],"first_contact_s":contact,"first_nonzero_tactile_s":touch})
    out.export("F01_original_rgb_chronology",fig,numeric,(*sources,*input_paths),
               "Original sampled RGB only. The numeric CSV lists each native exposure and whether it is shown.")


def fig_error_trace(out,frames,metrics,anchor,end,contact,touch,base,sources):
    fig=plt.figure(figsize=(10.6,9.6))
    grid=fig.add_gridspec(4,3,height_ratios=(1.45,1,1,1),left=.095,right=.98,
                          top=.882,bottom=.07,hspace=.25,wspace=.09)
    title(fig,"Tracking accuracy in native image coordinates",
          "First post-anchor regular exposure shown for each method. White dashed: offline reference. Missing errors leave a gap.")

    representative=frames[1] if len(frames)>1 else frames[0]
    rid=int(representative["frame_id"])
    shown_rgb=out.root/representative["rgb"]
    region_sources=[shown_rgb]
    image=plt.imread(shown_rgb)
    chosen={kind(r["method"]):r for r in metrics if int(r["frame_id"])==rid}
    for j,method in enumerate(COLORS):
        ax=fig.add_subplot(grid[0,j])
        r=chosen[method]
        ax.imshow(image)
        gt=r.get("gt_visible_mask")
        if gt:
            gt_path=out.root/gt
            if not gt_path.is_file():
                gt_path=base/gt
            gt_mask=np.load(gt_path,allow_pickle=False)
            if gt_mask.any():
                ax.contour(gt_mask,[.5],colors="white",linestyles="dashed",linewidths=.84)
            region_sources.append(gt_path)
        prediction=r.get("prediction_mask")
        if prediction:
            pred_path=out.root/prediction
            mask=np.load(pred_path,allow_pickle=False)
            if mask.any():
                ax.contour(mask,[.5],colors=COLORS[method],linewidths=1.3)
            region_sources.append(pred_path)
            status="region shown"
        else:
            status="no output region"
        ax.set_title(f"{DISPLAY[method]}  ·  {exact_time(r):.3f} s\n{status}",
                     fontsize=8.3,fontweight="normal")
        ax.axis("off")

    axes=[]
    for n in range(1,4):
        axes.append(fig.add_subplot(grid[n,:],sharex=axes[0] if axes else None))
    definitions=(("mask_iou","Visible-mask IoU"),("bbox_iou","Target-box IoU"),("center_error_px","Centroid error (px)"))
    rows_all=[]
    for i,(key,label) in enumerate(definitions):
        ax=axes[i]
        for method,color in COLORS.items():
            series=by_method(metrics,method)
            times=np.array([exact_time(r) for r in series])
            values=np.array([number(r.get(key)) for r in series])
            ax.plot(times,values,label=DISPLAY[method],color=color,marker=".",markersize=3,lw=1.15,
                    linestyle="--" if method=="V0" else "-")
        if i<2:
            ax.set_ylim(-.04,1.04)
            ax.set_yticks([0,.25,.5,.75,1])
            ax.tick_params(labelbottom=False)
        else:
            ax.set_ylim(bottom=0)
        marks(ax,contact,touch,annotate=i==0)
        ax.set_ylabel(label)
        ax.grid(axis="y")
    axes[-1].set_xlim(anchor-.05,end+.055)
    axes[-1].set_xlabel("MuJoCo simulation time (s)")
    keys=("trial","method","frame_id","source_step","delivery_step","is_new_observation","tracker_valid",
          "visual_observation_age","visual_quality_status","visual_reject_reason","mask_iou",
          "bbox_iou","center_error_px","prediction_depth_fraction","gt_visible_px","contact_label",
          "classification","prediction_mask","gt_visible_mask")
    for row in metrics:
        rows_all.append({**{k:row.get(k) for k in keys},"source_time_s":exact_time(row),
                        "first_contact_s":contact,"first_nonzero_tactile_s":touch,
                        "included_region_overlay_at_source_frame":int(row["frame_id"])==rid})
    out.export("F02_image_tracking_error",fig,rows_all,(*sources,*region_sources),
               "V0 stale geometric hold can be scored; tracker rejection has no admitted projection to score.")


def quality_field(row,pred,key):
    if row.get(key) not in (None,""):
        return number(row[key])
    return number((pred.get("diagnostics") or {}).get(key))


def fig_quality(out,metrics,predictions,threshold,sources):
    fig=plt.figure(figsize=(11,7.4))
    g=fig.add_gridspec(2,2,left=.145,right=.97,top=.86,bottom=.13,wspace=.51,hspace=.46)
    title(fig,"Measured tracking quality across the three frozen source groups",
          "Output mask IoU only. Dashed line is the offline score threshold. Rejections remain in the exposure counts.")
    quality_specs=(("features_inlier_fraction","Geometric inlier fraction",(.0,1.02)),
                   ("forward_backward_error_median_px","Median forward–backward error (px)",None))
    pred_map={(r["trial"],kind(r["method"]),int(r["frame_id"])):r for r in predictions}
    vseries=[r for r in metrics if kind(r["method"]) in ("V1","V2")]
    records=[]
    for row in vseries:
        method=kind(row["method"])
        pr=pred_map.get((row["trial"],method,int(row["frame_id"])),{})
        nums={k:quality_field(row,pr,k) for k,_,_ in quality_specs}
        records.append({**{k:row.get(k) for k in ("trial","method","frame_id","source_step","delivery_step",
                         "tracker_valid","visual_quality_status","visual_reject_reason","classification",
                         "track_tp","track_fp","correct_reject","mask_iou","bbox_iou","center_error_px")},
                        "source_time_s":exact_time(row),
                        "offline_diagnostic_iou_min":threshold,
                        **{k:float(v) if np.isfinite(v) else None for k,v in nums.items()}})
    for j,(key,label,limits) in enumerate(quality_specs):
        ax=fig.add_subplot(g[0,j])
        kinds={
            "view_contact_01":("o","Contact source"),
            "view_a_01":("^","Initialization control"),
            "view_clip_01":("D","FOV stress"),
        }
        for method in ("V2","V1"):
            for trial,(marker,_) in kinds.items():
                sub=[r for r in records if kind(r["method"])==method and r["trial"]==trial]
                x=np.array([number(r[key]) for r in sub],dtype=float)
                y=np.array([number(r.get("mask_iou")) for r in sub],dtype=float)
                valid=np.array([yes(r.get("tracker_valid")) for r in sub],dtype=bool)
                both=np.isfinite(x)&np.isfinite(y)&valid
                hollow=method=="V1"
                ax.scatter(x[both],y[both],s=(27 if trial=="view_clip_01" else 16) if hollow else
                           (19 if trial=="view_clip_01" else 11),alpha=.68,marker=marker,
                           facecolors="none" if hollow else COLORS[method],
                           edgecolors=COLORS[method] if hollow else "white",linewidths=.5 if hollow else .25)
        if threshold is not None:
            ax.axhline(threshold,color=GRAY,lw=.9,ls="--",zorder=0)
        ax.set_xlabel(label)
        ax.set_ylabel("Visible-mask IoU")
        ax.set_ylim(-.02,1.04)
        if limits:
            ax.set_xlim(*limits)
        ax.grid(axis="y")
        if j==0:
            signs=[Line2D([0],[0],color=COLORS[m],lw=2,label=m) for m in ("V1","V2")]
            signs.extend(Line2D([0],[0],color=GRAY,marker=marker,linestyle="",label=label,markersize=4)
                         for marker,label in kinds.values())
            ax.legend(handles=signs,loc="lower left",fontsize=7,ncol=2,frameon=False)

    outcome=fig.add_subplot(g[1,0])
    labels=["Accepted +\nmatched","False accept","Rejected","Other /\nunscored"]
    vals={m:[0,0,0,0] for m in ("V1","V2")}
    for r in records:
        method=kind(r["method"])
        if yes(r.get("track_tp")):
            index=0
        elif yes(r.get("track_fp")):
            index=1
        elif not yes(r.get("tracker_valid")) and r.get("visual_reject_reason"):
            index=2
        else:
            index=3
        vals[method][index]+=1
    y=np.arange(len(labels))
    for n,method in enumerate(("V1","V2")):
        yy=y+(.16 if n else -.16)
        outcome.barh(yy,vals[method],height=.28,color=COLORS[method])
        for loc,amount in zip(yy,vals[method]):
            outcome.annotate(str(amount),(amount,loc),xytext=(3,0),textcoords="offset points",va="center",fontsize=7)
    outcome.set_yticks(y,labels)
    outcome.invert_yaxis()
    outcome.set_xlabel("Original exposures")
    outcome.set_xlim(0,max(1,max(x for v in vals.values() for x in v))*1.24)
    outcome.set_title("Evaluation outcomes")

    reason=fig.add_subplot(g[1,1])
    reasons={m:Counter(str(r["visual_reject_reason"])
                       for r in records if kind(r["method"])==m and not yes(r["tracker_valid"])
                       and r.get("visual_reject_reason")) for m in ("V1","V2")}
    combined=reasons["V1"]+reasons["V2"]
    keylist=[k for k,_ in combined.most_common(4)]
    if len(combined)>len(keylist):
        for m in reasons:
            reasons[m]["all other reasons"]=sum(n for k,n in reasons[m].items() if k not in keylist)
        keylist.append("all other reasons")
    if keylist:
        yy=np.arange(len(keylist))
        for n,method in enumerate(("V1","V2")):
            reason.barh(yy+(.16 if n else -.16),[reasons[method][k] for k in keylist],height=.28,
                        color=COLORS[method],label=method)
        reason.set_yticks(yy,[str(k).replace("_"," ")[:36] for k in keylist])
        reason.tick_params(axis="y",labelsize=7)
        reason.invert_yaxis()
        reason.set_xlabel("Rejected original exposures")
        reason.set_title("Recorded rejection reasons")
    else:
        trials=list(kinds)
        yy=np.arange(len(trials))
        for n,m in enumerate(("V1","V2")):
            counts=[sum(r["trial"]==trial and kind(r["method"])==m and yes(r.get("track_fp")) for r in records)
                    for trial in trials]
            locs=yy+(.16 if n else -.16)
            reason.barh(locs,counts,height=.28,color=COLORS[m],label=m)
            for loc,amount in zip(locs,counts):
                reason.annotate(str(amount),(amount,loc),xytext=(3,0),textcoords="offset points",va="center",fontsize=7)
        reason.set_yticks(yy,[kinds[trial][1] for trial in trials])
        reason.tick_params(axis="y",labelsize=7)
        reason.invert_yaxis()
        largest=max(1,max(sum(r["trial"]==trial and kind(r["method"])==m and yes(r.get("track_fp"))
                              for r in records) for trial in trials for m in ("V1","V2")))
        reason.set_xlim(0,largest*1.18)
        reason.set_xlabel("Falsely accepted exposures")
        reason.set_title("False accepts by source · zero rejections")
    reason.legend(loc="upper right",frameon=False,fontsize=8)
    out.export("F03_quality_rejection_and_error",fig,records,sources,
               "Outcome distribution includes gated rejections. No error is fabricated for a rejected mask that was not retained.")


def canonical_decisions(rows,method):
    return sorted((r for r in rows if kind(r["method"])==method),key=lambda r:int(r["decision_step"]))


def positive_intervals(rows,key):
    intervals=[]
    for r in rows:
        if not yes(r.get(key)):
            continue
        start=exact_time(r,"decision_step")
        duration=number(r.get("decision_interval_s",.01))
        if not np.isfinite(duration) or duration<=0:
            continue
        if intervals and abs(sum(intervals[-1])-start)<1e-8:
            prior,span=intervals.pop()
            intervals.append((prior,span+duration))
        else:
            intervals.append((start,duration))
    return intervals


def fig_timeline(out,frames,metrics,decisions,anchor,end,contact,touch,bilateral,sources):
    fig,axes=plt.subplots(3,1,figsize=(11.0,7.5),sharex=True,
                         gridspec_kw={"left":.13,"right":.98,"top":.865,"bottom":.095,"hspace":.24,
                                      "height_ratios":[1.,1.18,1.25]})
    title(fig,"Archived visual and abstract tactile timing",
          "Original image events, causal replay decisions and tactile delivery are shown on the simulation clock.")
    exposure_ax=axes[0]
    levels={"RGB-D":3,"YOLO":2,"V1":1,"V2":0}
    et=[exact_time(f) for f in frames]
    exposure_ax.vlines(et,2.75,3.25,color="#677784",lw=.7)
    det_times=[exact_time(f) for f in frames if yes(f.get("accepted_detector_anchor",f.get("prediction_valid",f.get("detector_valid"))))]
    exposure_ax.scatter(det_times,[2]*len(det_times),color=COLORS["V0"],s=21)
    for method in ("V1","V2"):
        series=by_method(metrics,method)
        good=[exact_time(r) for r in series if yes(r["tracker_valid"]) and yes(r.get("is_new_observation"))]
        exposure_ax.scatter(good,[levels[method]]*len(good),color=COLORS[method],s=15)
    exposure_ax.set_yticks([3,2,1,0],["RGB-D source","YOLO accepted","V1 update","V2 update"])
    exposure_ax.set_ylim(-.45,3.5)
    exposure_ax.set_title("Native input and accepted source events",fontsize=10)
    exposure_ax.grid(axis="y")

    bands=axes[1]
    specs=(("V0","detector_current_valid","Current YOLO",5,"#b59661"),
           ("V0","stale_prior_available","Stale YOLO",4,COLORS["V0"]),
           ("V1","tracker_current_valid","V1 current",3,COLORS["V1"]),
           ("V2","tracker_current_valid","V2 current",2,COLORS["V2"]),
           ("V0","tactile_nonzero","Nonzero tactile",1,TOUCH))
    for m,key,label,level,color in specs:
        rr=canonical_decisions(decisions,m)
        bands.broken_barh(positive_intervals(rr,key),(level-.26,.52),facecolors=color,alpha=.85)
    for m,centre in (("V1",.13),("V2",-.13)):
        rr=canonical_decisions(decisions,m)
        bands.broken_barh(positive_intervals(rr,"tracker_contact_nonzero_supervised_overlap"),
                          (centre-.115,.23),facecolors=COLORS[m],alpha=.93)
    bands.set_yticks([5,4,3,2,1,0],["Current YOLO","Stale YOLO","V1 current","V2 current","Nonzero tactile","Verified overlap"])
    bands.set_ylim(-.45,5.5)
    bands.set_title("Causal decision timeline",fontsize=10)
    bands.grid(axis="y")

    touch_ax=axes[2]
    ref=canonical_decisions(decisions,"V0")
    ts=np.array([exact_time(r,"decision_step") for r in ref])
    for key,color,label in (("tactile_left","#337998","Left response"),("tactile_right",TOUCH,"Right response")):
        touch_ax.step(ts,[number(r.get(key)) for r in ref],where="post",color=color,lw=1.2,label=label)
    touch_ax.set_ylabel("Synthetic response")
    touch_ax.set_xlabel("MuJoCo simulation time (s)")
    touch_ax.legend(loc="upper left",frameon=False,ncol=2,fontsize=8)
    touch_ax.grid(axis="y")
    for j,ax in enumerate(axes):
        if bilateral is not None:
            ax.axvline(bilateral,color="#465260",lw=.9,ls="-.",alpha=.78)
        marks(ax,contact,touch,annotate=j==0)
    event_handles=[Line2D([0],[0],color=CONTACT,ls="--",lw=1,label=f"First contact {contact:.3f} s"),
                   Line2D([0],[0],color=TOUCH,ls=":",lw=1,label=f"First tactile {touch:.3f} s")]
    if bilateral is not None:
        event_handles.append(Line2D([0],[0],color="#465260",ls="-.",lw=1,label=f"First bilateral {bilateral:.3f} s"))
    fig.legend(handles=event_handles,frameon=False,ncol=3,loc="lower center",
               bbox_to_anchor=(.55,.012),fontsize=7.8)
    touch_ax.set_xlim(anchor-.04,end+.045)

    rows=[]
    for f in frames:
        rows.append({"clock":"native_regular_visual_source","source_step":f["source_step"],
                     "source_time_s":exact_time(f),"frame_id":f["frame_id"],"delivery_step":f.get("delivery_step"),
                     "detector_current_valid":f.get("accepted_detector_anchor",f.get("prediction_valid",f.get("detector_valid")))})
    for r in metrics:
        if kind(r["method"]) in ("V1","V2"):
            rows.append({"clock":"tracker_source_evaluation","source_step":r["source_step"],
                         "source_time_s":exact_time(r),"frame_id":r["frame_id"],"method":r["method"],
                         "tracker_current_valid":r["tracker_valid"],"is_new_observation":r.get("is_new_observation"),
                         "track_tp":r.get("track_tp"),"track_fp":r.get("track_fp")})
    rows.extend({"clock":"replay_decision",**r} for r in decisions)
    rows.extend({"clock":"physical_or_tactile_event","event":name,"source_time_s":t}
                for name,t in (("first_physical_contact",contact),("first_nonzero_tactile_delivery",touch),
                               ("first_bilateral_contact",bilateral)) if t is not None)
    out.export("F04_visual_tactile_timing",fig,rows,sources,
               "Simulation-time causal replay. Event-only images are excluded and timestamps do not represent real online vision delivery.")


def anchor_times(base):
    truth_path=base/"datasets/supervision/per_source/E02B__view_contact_01/physics_labels.jsonl"
    touch_path=base/"datasets/observations/E02B__view_contact_01__nominal/abstract_deliveries.jsonl"
    truth=read_jsonl(truth_path)
    touch=read_jsonl(touch_path)
    first=next(r for r in truth if r["label_valid"] and r["contact_label"]!="no_contact")
    bilateral=next((r for r in truth if r["label_valid"] and r["contact_label"]=="bilateral_contact"),None)
    first_tactile=next(r for r in touch if yes(r["valid_left"]) and yes(r["valid_right"]) and
                       any(r[s]>0 for s in ("left","right")))
    check(first["step"]==4961 and first_tactile["delivery_step"]==4965,"Unexpected archived onset anchor")
    return exact_time(first,"step"),exact_time(first_tactile,"delivery_step"),(
        exact_time(bilateral,"step") if bilateral else None),(truth_path,touch_path)


def main(root,output,base):
    seal=root/"audit/prediction_seal.json"
    check(seal.is_file(),"Sealed predictions required before plotting")
    sealed=json.loads(seal.read_text(encoding="utf-8"))
    check(sealed.get("pre_evaluation") is True,"Prediction seal must precede offline supervision")
    config=root/"configs/tracking_experiments.json"
    observations=root/f"datasets/derived/observation_index/{MAIN}.jsonl"
    predict=root/f"predictions/{MAIN}.jsonl"
    metrics_file=root/"evaluation/frame_metrics.csv"
    decisions_file=root/"evaluation/decision_timeline.csv"
    dataset_hashes=sealed["files_sha256"]
    relative_predict=readable(predict,root)
    check(digest(predict)==dataset_hashes[relative_predict],"Tracking prediction file changed after seal")
    obs=read_jsonl(observations)
    frames0=sorted((r for r in obs if yes(r.get("ingest_allowed"))),
                   key=lambda r:int(r["source_step"]))
    check(all(not yes(r.get("archive_event_only")) for r in frames0),"Event-only image admitted")
    check(len({r["frame_id"] for r in frames0})==len(frames0),"Duplicate vision exposure")
    last_detector=max(int(r["source_step"]) for r in frames0
                      if yes(r.get("accepted_detector_anchor",r.get("prediction_valid",r.get("detector_valid")))))
    check(last_detector==3000,"Unexpected last positive observation")
    frames=[r for r in frames0 if int(r["source_step"])>=last_detector]
    anchor=last_detector*DT
    end=exact_time(frames[-1])
    ids={int(f["frame_id"]) for f in frames}
    metrics_all=read_csv(metrics_file)
    metrics=[r for r in metrics_all if r["trial"]==MAIN and int(r["frame_id"]) in ids]
    check({kind(r["method"]) for r in metrics}=={"V0","V1","V2"},"Unexpected methods in evaluation")
    decisions=[r for r in read_csv(decisions_file) if r["trial"]==MAIN and
               last_detector<=int(r["decision_step"])]
    if decisions:
        end=max(end,max(exact_time(r,"decision_step") for r in decisions))
    check({kind(r["method"]) for r in decisions}=={"V0","V1","V2"},"Unexpected methods in timing evaluation")
    protocol=json.loads(config.read_text(encoding="utf-8"))
    all_trials=[r["trial"] for r in protocol.get("trials",[{"trial":MAIN}])]
    prediction_sources=[root/f"predictions/{name}.jsonl" for name in all_trials]
    predictions=[]
    for name,path in zip(all_trials,prediction_sources):
        check(digest(path)==dataset_hashes[readable(path,root)],"Tracking prediction file changed after seal")
        predictions.extend({"trial":name,**r} for r in read_jsonl(path))
    contact,touch,bilateral,archive_paths=anchor_times(base)
    out=Outputs(root,output,seal)
    fig_gallery(out,frames,metrics,anchor,contact,touch,(config,observations,metrics_file,*archive_paths))
    fig_error_trace(out,frames,metrics,anchor,end,contact,touch,base,(config,observations,metrics_file,*archive_paths))
    fig_quality(out,metrics_all,predictions,protocol.get("offline_mask_iou_diagnostic_min"),
                (config,metrics_file,*prediction_sources))
    fig_timeline(out,frames,metrics,decisions,anchor,end,contact,touch,bilateral,
                 (config,observations,metrics_file,decisions_file,*archive_paths))
    out.finish()
    print("Wrote four auditable PNG/PDF figures for",MAIN,"to",out.path)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--output",type=Path)
    p.add_argument("--base-vt",type=Path,default=BASE)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    main(root,(a.output or root).resolve(),a.base_vt.resolve(strict=True))
