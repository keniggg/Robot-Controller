"""Create publication plots using only sealed quality decisions and evaluated frames."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
TRACK = VERSIONS / "SIM-VT-TRACK-01_20261119T072254Z_4f4936"
VT = VERSIONS / "SIM-E03-B-VT-01_20261119T024013Z_06829a"
MAIN, STRESS, CONTROL = "view_contact_01", "view_clip_01", "view_a_01"
METHODS = ("V1", "V2")
POLICIES = ("Q0", "Q-age", "Q1", "Q-all-reject")
POLICY_COLOURS = {"Q0":"#526b83", "Q-age":"#83704b", "Q1":"#006b61", "Q-all-reject":"#764452"}
STATE_COLOURS = {"VALID":"#257565","UNCERTAIN":"#d7a047","REJECTED":"#9d4a58",
                 "PENDING_REACQUIRE":"#765e91","MISSING":"#c7ced5"}
METHOD_COLOURS = {"V1":"#2d6d9f", "V2":"#ac5239"}
DARK, QUIET = "#213342", "#516575"
TRACK_COLOUR, GT_COLOUR, OUTSIDE_COLOUR = "#30c1d9", "#f6b842", "#c064cc"
T0, CONTACT, TOUCH, BOTH, END = 6.000, 9.922, 9.930, 10.616, 11.720
plt.rcParams.update({
    "font.family":"DejaVu Sans", "font.size":9, "text.color":DARK,
    "axes.labelcolor":DARK, "axes.spines.top":False, "axes.spines.right":False,
    "axes.titlelocation":"left", "axes.titleweight":"bold", "axes.linewidth":0.7,
    "xtick.color":DARK,"ytick.color":DARK,"grid.alpha":0.22,"grid.color":"#8597a7",
    "savefig.facecolor":"white","pdf.fonttype":42,
})


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_csv(path):
    with path.open(newline="",encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def read_jsonl(path):
    with path.open(encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda:handle.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def truth(value):
    return value is True or str(value).lower() in {"1", "true", "1.0"}


def number(value):
    return float(value) if value not in (None,"","None","null") else np.nan


def value(row, *names):
    return next((row[n] for n in names if row.get(n) not in (None,"")),None)


def state(row):
    text = value(row,"state","gate_state","visual_quality_state")
    return "MISSING" if text is None else text.upper()


def rel(path, root):
    try:
        return path.relative_to(root).as_posix()
    except ValueError:
        return str(path)


def normalize_policy(text):
    return {"Q-reject-all":"Q-all-reject","Q-all":"Q-all-reject","ALL_REJECT":"Q-all-reject",
            "all-reject":"Q-all-reject","ALL-REJECT":"Q-all-reject","Q_AGE":"Q-age"}.get(text,text)


def build_index(records, keys):
    index = {}
    for row in records:
        row = dict(row)
        if "policy" in keys:
            row["policy"] = normalize_policy(value(row,"policy","gate"))
        for field in ("frame_id","decision_step"):
            if field in keys:
                row[field] = int(row[field])
        key = tuple(row[k] for k in keys)
        require(key not in index,"Duplicate figure source key: "+str(key))
        index[key] = row
    return index


def integrity_ledger(root):
    return dict(line.strip().split("  ",1)[::-1] for line in (root/"SHA256SUMS").read_text().splitlines() if line.strip())


class FigurePackage:
    def __init__(self, root, output, track, vt, seal, common):
        self.root, self.output = root, output
        self.archives = {track:integrity_ledger(track),vt:integrity_ledger(vt)}
        self.checked = {}
        self.seal = seal
        self.common = [seal, *common]
        self.figure_root = output/"figures"
        self.results = []
        for name in ("thesis_png","thesis_pdf","numerical_sources"):
            (self.figure_root/name).mkdir(parents=True,exist_ok=True)

    def file_hash(self, path):
        if path in self.checked:
            return self.checked[path]
        digest = sha(path)
        for archive, ledger in self.archives.items():
            if archive in path.parents:
                require(ledger.get(rel(path,archive))==digest,"Frozen source hash differs: "+str(path))
        self.checked[path] = digest
        return digest

    def export(self, key, fig, data, sources, scope):
        target = {
            "png": self.figure_root/"thesis_png"/(key+".png"),
            "pdf": self.figure_root/"thesis_pdf"/(key+".pdf"),
            "numbers":self.figure_root/"numerical_sources"/(key+".csv"),
        }
        require(not any(p.exists() for p in target.values()),"Figure artifacts already exist")
        columns = list(dict.fromkeys(k for row in data for k in row))
        require(bool(columns),"Empty numerical source")
        with target["numbers"].open("x",newline="",encoding="utf-8") as handle:
            writer = csv.DictWriter(handle,fieldnames=columns)
            writer.writeheader()
            writer.writerows(data)
        fig.savefig(target["png"],dpi=300)
        fig.savefig(target["pdf"],metadata={"Title":key,"CreationDate":None,"ModDate":None})
        plt.close(fig)
        self.results.append({
            "figure":key,"scope":scope,"numeric_rows":len(data),
            "artifacts":{k:{"path":rel(p,self.output),"sha256":sha(p)} for k,p in target.items()},
            "source_paths_and_sha256":[{"path":rel(p,self.root),"sha256":self.file_hash(p)}
                                      for p in dict.fromkeys([*self.common,*sources])],
        })

    def finish(self):
        script = Path(__file__).resolve()
        manifest = {"generator":rel(script,self.root),"generator_sha256":sha(script),
                    "scope":"post-seal independent evaluation of archived data only",
                    "figures":self.results}
        with (self.figure_root/"figure_manifest.json").open("x",encoding="utf-8") as handle:
            json.dump(manifest,handle,ensure_ascii=False,indent=2)
            handle.write("\n")


def figure_headline(fig, title, subtitle):
    fig.text(.065,.969,title,fontsize=15.5,fontweight="bold",va="top")
    fig.text(.065,.920,subtitle,fontsize=8.4,color=QUIET,va="top")


def mask_outline(ax, mask, colour):
    if mask is None:
        return
    if mask.any() and not mask.all():
        ax.contour(mask.astype(float),levels=[.5],colors=[colour],linewidths=1.0)


def raster_edge(ax, shape):
    h, w = shape
    ax.plot([-.5,w-.5,w-.5,-.5,-.5],[-.5,-.5,h-.5,h-.5,-.5],
            color="#8294a2",ls=(0,(3,3)),lw=.75,clip_on=True)
    ax.set(xlim=(-.5,w-.5),ylim=(h-.5,-.5))


def fig_reveal(out, track, vt, frame_index, online):
    roles = {"view_clip_01":"Stress", "view_contact_01":"Contact"}
    indices = {
        trial:track/"datasets/derived/observation_index"/(trial+".jsonl")
        for trial in roles
    }
    observation = {
        (trial,int(r["frame_id"])):r for trial,path in indices.items()
        for r in read_jsonl(path) if truth(r["ingest_allowed"])
    }
    displayed = [(STRESS,i) for i in (56,59,64,65)]+[(MAIN,158)]
    fig = plt.figure(figsize=(13.3,7.7))
    figure_headline(fig,"A locally consistent mask can miss a newly visible region",
                    "Fixed native-pixel viewports retain relevant raster boundaries • Independent labels shown only for scoring")
    grid = fig.add_gridspec(2,5,left=.065,right=.98,bottom=.13,top=.842,wspace=.075,hspace=.31)
    sources = list(indices.values())
    for col,(trial,fid) in enumerate(displayed):
        r = frame_index[trial,"V1",fid,"Q1"]
        raw = observation[trial,fid]
        px, py = track/raw["rgb"], track/raw["depth"]
        pg = vt/r["gt_visible_mask"]
        p1 = track/r["prediction_mask"]
        sources.extend([px,py,pg,p1])
        for source in (px,py,pg,p1):
            out.file_hash(source)
        rgb, depth = plt.imread(px), np.load(py,allow_pickle=False)
        gt, estimate = np.load(pg,allow_pickle=False)>0, np.load(p1,allow_pickle=False)>0
        shape = gt.shape
        require(shape==estimate.shape==depth.shape==rgb.shape[:2],"Overlay raster shape mismatch")
        h=online[trial,"V1",fid]
        outside_ref=h.get("outside_support_mask")
        outside=None
        if outside_ref:
            candidate=(out.root/outside_ref).resolve(strict=True)
            require(out.root in candidate.parents,"Outside support asset outside this release")
            out.file_hash(candidate)
            sources.append(candidate)
            outside=np.load(candidate,allow_pickle=False)>0
            require(outside.shape==shape,"Outside support raster shape mismatch")
        depth = np.ma.masked_where(~np.isfinite(depth) | (depth<=0),depth)
        upper, lower = [fig.add_subplot(grid[row,col]) for row in range(2)]
        upper.imshow(rgb)
        image = lower.imshow(depth,cmap="viridis",vmin=.07,vmax=.50)
        for ax in (upper,lower):
            mask_outline(ax,gt,GT_COLOUR)
            mask_outline(ax,estimate,TRACK_COLOUR)
            mask_outline(ax,outside,OUTSIDE_COLOUR)
            raster_edge(ax,shape)
            if trial == STRESS:
                ax.set(xlim=(shape[1]-250.5,shape[1]-.5),ylim=(354.5,151.5))
            else:
                ax.set(xlim=(261.5,511.5),ylim=(shape[0]-.5,shape[0]-203.5))
            ax.set_axis_off()
        upper.set_title(f"{roles[trial]} #{fid}  •  {float(r['source_time_s']):.3f} s",fontsize=8.5,pad=5)
        pixels = h["features"].get("outside_support_pixels")
        suffix="" if pixels is None else f"  •  outside {pixels} px"
        note=f"Q1 {state(r)}  •  IoU {float(r['mask_iou']):.3f}"+suffix
        upper.text(.50,-.14,note,transform=upper.transAxes,fontsize=7.1,
                   ha="center",va="top",color=STATE_COLOURS.get(state(r),DARK))
    cax=fig.add_axes([.65,.095,.30,.018])
    fig.colorbar(image,cax=cax,orientation="horizontal",label="Camera axial depth (m)")
    fig.legend(handles=[Line2D([0],[0],color=TRACK_COLOUR,label="V1 visible-mask estimate"),
                        Line2D([0],[0],color=GT_COLOUR,label="Independent visible-region label"),
                        Line2D([0],[0],color="#8294a2",ls="--",label="Raster boundary"),
                        Line2D([0],[0],color=OUTSIDE_COLOUR,label="Unassigned outside support")],
               loc="lower left",bbox_to_anchor=(.062,.057),frameon=False,fontsize=7.5,ncol=2)
    data = []
    for trial,fid in [(STRESS,i) for i in range(55,67)]+[(MAIN,158)]:
        viewport = ("last 250 raster columns, y=152–354 inclusive" if trial==STRESS
                    else "x=262–511 inclusive, last 203 raster rows")
        for method in METHODS:
            q = frame_index[trial,method,fid,"Q1"]
            h=online[trial,method,fid]
            raw=observation[trial,fid]
            data.append({"shown":(trial,fid) in displayed and method=="V1",
                         "shown_viewport":viewport,
                         "original_rgb":raw["rgb"],"original_depth":raw["depth"],
                         "outside_support_mask":h.get("outside_support_mask"),
                         "outside_support_pixels":h.get("features",{}).get("outside_support_pixels"),
                         "active_edges":json.dumps(h.get("features",{}).get("reveal_active_edges")),
                         **q})
    out.export("F01_reveal_mask_comparison",fig,data,sources,
               "Observed archive crops with independently overlaid labels, no reconstruction or new rendering.")


def plot_series(ax, data, key, method, label=None, linestyle="-"):
    t=[float(r["source_time_s"]) for r in data]
    y=[number(r.get(key)) for r in data]
    style=(0,(4,3)) if method=="V1" else linestyle
    ax.plot(t,y,color=METHOD_COLOURS[method],lw=1.05,ls=style,
            marker="o" if len(t)<40 else None,
            markerfacecolor="none" if method=="V1" else METHOD_COLOURS[method],
            markersize=3.0 if method=="V1" else 2.6,zorder=4 if method=="V1" else 3,label=label)


def fig_separation(out, frame_index, online_features, track):
    fig, axs = plt.subplots(5,2,figsize=(10.7,9.5))
    fig.subplots_adjust(left=.105,right=.979,bottom=.085,top=.87,hspace=.13,wspace=.19)
    figure_headline(fig,"Internal consistency and visible-area accuracy separate",
                    "Segmentation IoU is an independent offline diagnostic. The dashed qualifying line is fixed at 0.50.")
    data=[]
    key_aliases = {
        "forward_backward_px":("fb_median_px","fb_error_median_px"),
        "v2_reprojection_px":("reprojection_error_median_px","geometric_reprojection_median_px"),
        "v2_depth_residual_mm":("depth_residual_median_m","projected_depth_residual_median_m"),
    }
    for c,trial in enumerate((STRESS, MAIN)):
        lo,hi=(3.270,4.080) if trial==STRESS else (T0,END)
        q1_stop=min((float(r["source_time_s"]) for (g,m,f,p),r in frame_index.items()
                     if g==trial and p=="Q1" and 3.270<=float(r["source_time_s"])<3.600
                     and state(r)=="REJECTED"),default=None) if trial==STRESS else None
        for method in METHODS:
            series=[]
            for key,row in frame_index.items():
                g,m,f,p=key
                when=float(row["source_time_s"])
                if g!=trial or m!=method or p!="Q1" or not lo<=when<=hi:
                    continue
                features=online_features.get((trial,method,f),{})
                local={k:number(value(row,*names)) for k,names in key_aliases.items()}
                local["v2_depth_residual_mm"]*=1000.
                series.append({**row,**local,
                    "outside_support_pixels":features.get("outside_support_pixels"),
                    "old_outside_support_pixels":features.get("old_outside_support_pixels"),
                    "reveal_active_edges":json.dumps(features.get("reveal_active_edges")),
                    "border_margins_px":json.dumps(features.get("border_margins_px")),
                    "pose_inward_median_px_by_edge":json.dumps(features.get("pose_inward_median_px_by_edge"))})
            series.sort(key=lambda r:float(r["source_time_s"]))
            require(series,"No evaluated records for source "+trial)
            data.extend(series)
            plot_series(axs[0,c],series,"mask_iou",method,method)
            plot_series(axs[1,c],series,"forward_backward_px",method)
            if method=="V2":
                plot_series(axs[2,c],series,"v2_reprojection_px",method)
                plot_series(axs[3,c],series,"v2_depth_residual_mm",method)
            plot_series(axs[4,c],series,"outside_support_pixels",method)
        for i,ax in enumerate(axs[:,c]):
            ax.set_xlim(lo,hi)
            ax.grid(axis="y")
            if i<4:
                ax.tick_params(labelbottom=False)
            if trial==STRESS:
                ax.axvspan(3.600,4.000,color="#e4b77a",alpha=.24,lw=0)
                ax.axvline(4.000,color="#286848",ls=":",lw=1)
                if q1_stop is not None:
                    ax.axvline(q1_stop,color="#a14c75",ls="-.",lw=.9)
            else:
                ax.axvline(CONTACT,color="#983f39",ls="--",lw=1)
        axs[0,c].axhline(.50,color="#657886",ls="--",lw=.9)
        axs[0,c].set_ylim(0,1.02)
        axs[0,c].set_title("Seen stress sequence" if trial==STRESS else "Seen contact sequence",pad=7)
        axs[4,c].set_xlabel("Archived simulation time (s)")
    axs[0,0].legend(frameon=False,fontsize=7.5,ncol=2,loc="lower left")
    for i,title in enumerate(("Visible-mask IoU","KLT FB median (px)","V2 reproj. median (px)","V2 depth median (mm)","Outside support (px)")):
        axs[i,0].set_ylabel(title)
    fig.text(.105,.023,"Magenta: first Q1 reject. Shading: original false acceptances. Green: detector reinitialization.",fontsize=8,color=QUIET)
    out.export("F02_local_consistency_vs_coverage",fig,data,[track/"evaluation/frame_metrics.csv"],
               "Complete main interval after its last YOLO plus the original stress failure and recovery.")


def protocol_stats(frame_index):
    subsets = {
        "all three seen groups": lambda r: True,
        "seen stress group": lambda r: r["trial"]==STRESS,
        "seen contact exposures": lambda r: r["trial"]==MAIN and truth(r.get("source_physical_contact")),
    }
    result={}
    for subset, belongs in subsets.items():
        for method in METHODS:
            for policy in POLICIES:
                selected = [r for r in frame_index.values() if r["method"]==method and
                            r["policy"]==policy and belongs(r) and truth(r.get("is_archive_tracker_update",r.get("is_new_tracker_update")))
                            and np.isfinite(number(r.get("mask_iou")))]
                require(bool(selected),"No records for "+subset)
                good = [r for r in selected if number(r["mask_iou"])>=.50]
                bad = [r for r in selected if number(r["mask_iou"])<.50]
                good_kept = sum(state(r)=="VALID" for r in good)
                fa = sum(state(r)=="VALID" for r in bad)
                correct_reject = sum(state(r)=="REJECTED" for r in bad)
                wrong_reject = sum(state(r)=="REJECTED" for r in good)
                uncertain_bad = sum(state(r) in ("UNCERTAIN","PENDING_REACQUIRE") for r in bad)
                uncertain_good = sum(state(r) in ("UNCERTAIN","PENDING_REACQUIRE") for r in good)
                accepted = good_kept+fa
                result[subset,method,policy] = {
                    "subset":subset,"method":method,"policy":policy,"exposures_with_iou":len(selected),
                    "independent_physical_groups":len({r.get("source_group",r["trial"]) for r in selected}),
                    "qualified_iou_exposures":len(good),"low_iou_exposures":len(bad),
                    "retained_qualified_exposures":good_kept,"accepted_exposures":accepted,
                    "false_accepts":fa,"correct_rejects":correct_reject,"wrong_rejects":wrong_reject,
                    "abstain_low_iou":uncertain_bad,"abstain_qualifying_iou":uncertain_good,
                    "total_coverage":accepted/len(selected),
                    "usable_coverage":good_kept/len(good) if good else None,
                    "selective_risk":fa/accepted if accepted else None,
                    "selective_risk_defined":bool(accepted),
                }
    return result


def fig_policy(out, frame_index, policy_summary):
    data = protocol_stats(frame_index)
    fig, axes = plt.subplots(2,2,figsize=(11.3,7.9))
    fig.subplots_adjust(left=.09,right=.97,bottom=.105,top=.867,hspace=.46,wspace=.31)
    figure_headline(fig,"Policy risk and retention on the seen archive",
                    "Frozen tracker-update cohort. UNCERTAIN and PENDING withhold. All-reject has zero coverage and undefined risk.")
    for row,method in enumerate(METHODS):
        left,right = axes[row]
        ords = np.arange(len(POLICIES))
        clip = [data["seen stress group",method,k] for k in POLICIES]
        main = [data["seen contact exposures",method,k] for k in POLICIES]
        all_data = [data["all three seen groups",method,k] for k in POLICIES]
        offsets=(-.28,-.14,0.,.14,.28)
        bar_fields=("false_accepts","correct_rejects","abstain_low_iou","wrong_rejects","abstain_qualifying_iou")
        bar_labels=("False accept","Correct reject","Abstain, low IoU","Reject, usable","Abstain, usable")
        colours=("#ae513b","#368175","#cb9550","#83596b","#a1a9b2")
        for offset,k,label,colour in zip(offsets,bar_fields,bar_labels,colours):
            left.bar(ords+offset,[r[k] for r in clip],width=.125,label=label,color=colour)
        right.scatter([r["total_coverage"]*100 for r in all_data if r["selective_risk_defined"]],
                      [r["selective_risk"]*100 for r in all_data if r["selective_risk_defined"]],
                      c=[POLICY_COLOURS[r["policy"]] for r in all_data if r["selective_risk_defined"]],s=48,
                      edgecolors="white",linewidths=.7,zorder=4)
        # Identical operating points share a text label and keep their exact coordinates.
        points={}
        for r in all_data:
            if r["selective_risk_defined"]:
                points.setdefault((r["total_coverage"],r["selective_risk"]),[]).append(r["policy"])
        right.set_xlim(-3,104)
        y_max=max((risk*100 for _,risk in points),default=0.)
        right.set_ylim(-max(.12,.08*y_max),max(.75,y_max*1.32+.12))
        for (cov,risk),labels in points.items():
            right.annotate(" / ".join(labels),(cov*100,risk*100),xytext=(-5,7) if cov>.66 else (5,7),
                           textcoords="offset points",ha="right" if cov>.66 else "left",fontsize=7.2)
        right.text(.025,.94,"Contact usable kept / 27\n"+"  |  ".join(
            f"{p} {r['retained_qualified_exposures']}" for p,r in zip(POLICIES[:3],main[:3])),
                   transform=right.transAxes,va="top",fontsize=7.1,color=QUIET)
        left.set_xticks(ords,labels=["Q0","Q-age","Q1","All reject"])
        left.set_ylabel("Seen stress exposures")
        left.set_title(f"{method} · error and withholding counts")
        right.set_ylabel("Selective risk among accepted (%)")
        right.set_xlabel("Coverage of scored tracker updates (%)")
        right.set_title(f"{method} · frozen operating points")
        left.grid(axis="y")
        right.grid()
    handles,labels = axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,frameon=False,ncol=5,loc="lower center",bbox_to_anchor=(.5,.025),fontsize=7.4)
    out.export("F03_policy_risk_and_coverage",fig,list(data.values()),[policy_summary],
               "Tracker-update exposure denominators. No threshold sweep or independent-generalization claim.")


def grouped_segments(records,key="state"):
    ordered=sorted(records,key=lambda r:float(r["decision_time_s"]))
    runs=[]
    for r in ordered:
        t=float(r["decision_time_s"])
        width=number(r.get("decision_interval_s"))
        if not np.isfinite(width):
            width=.010
        if width<=0:
            continue
        code=state(r) if key=="state" else truth(r.get(key))
        if runs and runs[-1][2]==code and abs(runs[-1][1]-t)<1e-8:
            runs[-1]=(runs[-1][0],t+width,code)
        else:
            runs.append((t,t+width,code))
    return runs


def fig_timing(out, decisions, track, vt):
    fig,(touch_ax,quality_ax)=plt.subplots(2,1,figsize=(11.5,6.9),sharex=True,
                                          gridspec_kw={"height_ratios":[1,1.75]})
    fig.subplots_adjust(left=.132,right=.982,bottom=.156,top=.85,hspace=.23)
    figure_headline(fig,"Causal policy decisions and abstract tactile evidence",
                    "Original nominal replay grid. RGB-D source frames and actual online publication clocks are distinct.")
    anchor=read_json(track/"evaluation/summary.json")["trial_results"][MAIN]["anchors"]
    anchors=(float(anchor["last_quality_detector_time_s"]),float(anchor["first_physical_contact"]["time_s"]),
             float(anchor["first_valid_nonzero_abstract_tactile"]["delivery_time_s"]),
             float(anchor["first_bilateral_contact"]["time_s"]))
    require(np.allclose(anchors,(T0,CONTACT,TOUCH,BOTH),atol=1e-9,rtol=0),"Archive timing anchor changed")
    m=[r for r in decisions.values() if r["trial"]==MAIN and float(r["decision_time_s"])>=T0]
    require(bool(m),"Missing main replay grid")
    packets=sorted((r for r in m if r["method"]=="V1" and r["policy"]=="Q0"),
                   key=lambda r:float(r["decision_time_s"]))
    x=[float(r["decision_time_s"]) for r in packets]
    for name,color in (("left","#4b7291"),("right","#9b4b62")):
        v=[number(r.get("tactile_"+name)) for r in packets]
        touch_ax.step(x,v,where="post",label=name.capitalize()+" synthetic tactile",color=color,lw=1.3)
    touch_ax.set_ylabel("Abstract tactile value")
    touch_ax.legend(loc="upper left",frameon=False,ncol=2,fontsize=7.4)
    touch_ax.grid(axis="y")
    tick_labels=[]
    state_count=Counter()
    for row,(method,policy) in enumerate((m,p) for m in METHODS for p in POLICIES[:3]):
        records=[r for r in m if r["method"]==method and r["policy"]==policy]
        y=5-row
        for lo,hi,status in grouped_segments(records):
            quality_ax.broken_barh([(lo,hi-lo)],(y-.25,.5),facecolors=STATE_COLOURS.get(status,STATE_COLOURS["MISSING"]),
                                   edgecolor="none",zorder=3)
            state_count[status]+=1
        for lo,hi,on in grouped_segments(records,"gate_scored_contact_acquired_nonzero_overlap"):
            if on:
                quality_ax.plot([lo,hi],[y-.34,y-.34],lw=1.7,color="#29343f",solid_capstyle="butt",zorder=4)
        tick_labels.append(method+" "+policy)
    quality_ax.set_yticks(np.arange(5,-1,-1),labels=tick_labels)
    quality_ax.tick_params(axis="y",length=0)
    quality_ax.set_ylim(-.54,5.49)
    for ax in (touch_ax,quality_ax):
        ax.axvline(CONTACT,color="#a44335",ls="--",lw=.95,zorder=5)
        ax.axvline(TOUCH,color="#78437f",ls=":",lw=1.,zorder=5)
        ax.axvline(BOTH,color="#5d6572",ls="-.",lw=.8,zorder=2)
        ax.axvspan(CONTACT,END,color="#f0dcd7",alpha=.22,lw=0,zorder=0)
        ax.set_xlim(T0,END)
    quality_ax.set_xlabel("Archived simulation time (s)")
    side = [Patch(facecolor=STATE_COLOURS[k],label=k) for k in
            ("VALID","UNCERTAIN","REJECTED","PENDING_REACQUIRE") if k in state_count]
    side.append(Line2D([0],[0],color="#29343f",lw=1.7,label="Scored contact-acquired overlap"))
    fig.legend(handles=side,loc="lower left",bbox_to_anchor=(.128,.052),ncol=3,frameon=False,fontsize=7.3)
    fig.text(.132,.030,"First contact 9.922 s   •   First nonzero tactile delivery 9.930 s   •   First bilateral contact 10.616 s",fontsize=7.5,color=QUIET)
    ident=vt/"datasets/supervision/per_source/E02B__view_contact_01/physics_labels.jsonl"
    orig=track/"evaluation/decision_timeline.csv"
    out.export("F04_contact_visual_tactile_timing",fig,m,[ident,orig],
               "All policies and both methods retained in numeric sources. Plot shows the three tested retention policies, excluding the trivial all-reject strip.")


def verify_seal(root, seal_path, online_path):
    result=read_json(seal_path)
    require(result.get("supervision_loaded") is False and result.get("all_writers_exited") is True,
            "Missing closed observation-only quality seal")
    files=result.get("files_sha256",{})
    require(files.get(rel(online_path,root))==sha(online_path),"Online decision file is checksum-invalid")
    config=root/"configs/quality_protocol.json"
    require(result.get("config_sha256")==sha(config),"Quality protocol digest differs from seal")
    return files


def main(opt):
    root=Path(opt.root).resolve()
    output=root if opt.output is None else Path(opt.output).resolve()
    track,vt=Path(opt.track).resolve(),Path(opt.vt).resolve()
    evaluation=root/"evaluation" if opt.evaluation is None else Path(opt.evaluation).resolve()
    frame_path=evaluation/"frame_metrics.csv"
    decision_path=evaluation/"contact_timeline.csv"
    policy_summary=evaluation/"policy_summary.csv"
    online=root/"results/quality_decisions.jsonl"
    seal=root/"audit/online_decision_seal.json"
    expected_assets = verify_seal(root,seal,online)
    packages=[frame_path,decision_path,policy_summary,online,root/"configs/quality_protocol.json",
              track/"evaluation/summary.json"]
    packages.extend(p for p in (root/"audit/evaluation_input_lineage.json",evaluation/"evaluation_input_lineage.json") if p.is_file())
    out = FigurePackage(root,output,track,vt,seal,packages)
    frame_index=build_index(read_csv(frame_path),("trial","method","frame_id","policy"))
    decisions=build_index(read_csv(decision_path),("trial","method","decision_step","policy"))
    flat=build_index(read_jsonl(online),("trial","method","frame_id"))
    features={k:val.get("features",{}) for k,val in flat.items()}
    for row in flat.values():
        asset=row.get("outside_support_mask")
        if asset:
            require(expected_assets.get(asset)==out.file_hash(root/asset),"Candidate support is unsealed or altered")
    fig_reveal(out,track,vt,frame_index,flat)
    fig_separation(out,frame_index,features,track)
    fig_policy(out,frame_index,policy_summary)
    fig_timing(out,decisions,track,vt)
    out.finish()


if __name__=="__main__":
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--root",required=True,type=Path)
    arg.add_argument("--output",type=Path)
    arg.add_argument("--evaluation",type=Path,help="Independent evaluation directory for scratch QA")
    arg.add_argument("--track",type=Path,default=TRACK)
    arg.add_argument("--vt",type=Path,default=VT)
    main(arg.parse_args())
