"""Plot historical controls from sealed numerical inputs. Never calls the detector or simulator."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image

PARENT="SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
DIAG="SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910"
BLUE="#24598a"
GOLD="#b85020"
GRAY="#445264"
TEAL="#008474"
TAG1="Historical controls from one physical source  •  simulation-derived  •  frozen YOLO  •  same carton instance"
TAG2="OBSPOSE protocol: controlled observation-pose comparison  •  no-contact experiment (formal A/B scope)"
KEYS=["H02_historical_rgbd_projection","H03_historical_candidate_distributions","H04_historical_detection_stages","H05_historical_visibility_and_matched_score"]

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def write_json(p,x):
    p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
def source(root):
    table=root/"results/historical_controls.csv"
    tab=list(csv.DictReader(table.open(encoding="utf-8-sig",newline="")))
    sealed=json.loads((root/"audit/detector_p0_receipt.json").read_text())
    assert digest(table)==sealed["controls_sha256"]
    parent=root.parent/PARENT
    diag=root.parent/DIAG
    sen=parent/"supervision/visible_frames.jsonl"
    ref=next(line.split("  ",1)[0] for line in (parent/"SHA256SUMS").read_text().splitlines() if line.endswith("  supervision/visible_frames.jsonl"))
    assert digest(sen)==ref
    raw={r["frame_id"]:r for r in map(json.loads,sen.open()) if r["frame_id"] in {303,411,1391,1411}}
    examples=[]
    groups={"early":[],"late":[]}
    edges=None
    traj=[]
    for r in tab:
        i=int(r["frame_id"])
        g="early" if i in (303,304,411,975) else "late"
        n=Path(r["diagnostic_npz_path"])
        assert digest(n)==r["diagnostic_npz_sha256"]
        with np.load(n,allow_pickle=False) as ar:
            scores=ar["class_probabilities"][:,0].astype(float)
        # Decode only for the historical score histogram. No rounding before membership.
        qq=float(scores[scores>0].min()) if np.any(scores>0) else None
        groups[g].append((r,scores,qq))
        if i in raw:
            examples.append(dict(frame_id=i, rgb_ref=r["rgb_path"],rgb_sha256=r["rgb_sha256"],depth_ref=r["depth_path"],depth_sha256=r["depth_sha256"],
               projected_bbox_xyxy=raw[i]["box_skin_fov_geometry"]["projected_box_uvuv"],fov=float(r["full_projection_fraction"]),
               supervision_path=str(sen),supervision_sha256=ref))
        traj.append(dict(frame_id=i,group=g,full_projection_fraction=float(r["full_projection_fraction"]),matched_max_score=float(r["matched_max_score"]),
                         full_image_max_score=float(r["full_image_max_score"]),accepted=r["legal_anchor"]=="True"))
    lo=min(entry[2] for values in groups.values() for entry in values if entry[2] is not None)
    thresholds=np.unique(np.r_[np.logspace(np.floor(np.log10(lo)),0,140),.5])
    hist={};stats={}
    levels=["Decoded","Confidence","NMS","Instance mask","Legal anchor"]
    for g,items in groups.items():
        samples=np.concatenate([item[1] for item in items]); denom=len(samples)
        hist[g]=dict(exposures=len(items),candidate_count=denom,count_zero=int(np.sum(samples==0)),
                     number_strictly_above=[int(np.sum(samples>q)) for q in thresholds])
        def pipeline(r):
            return [int(r["decoded"]),int(r["after_conf"]),int(r["after_nms"]),int(r["instance_masks"]),int(r["legal_anchor"]=="True")]
        rec=np.asarray([pipeline(row) for row,_,_ in items],int)
        stats[g]=dict(exposures=len(items),rows=rec.sum(axis=0).tolist(),exposures_with_any=(rec>0).sum(axis=0).tolist())
    common=dict(historical_table_sha256=digest(table),physical_source_groups=1,formal_ab_evidence=False,
        group_definitions={"early":[303,304,411,975],"late":[1391,*range(1411,1424)]})
    return [dict(common,frames=examples,depth_display_range_m=[.03,.35],depth_overflow_color="light gray",missing_color="black",
                 projected_box_definition="axis-aligned full target envelope bounding box from independent archived pinhole geometry"),
            dict(common,thresholds=thresholds.tolist(),survival=hist,inequality="strictly greater",scope="all raw class probabilities before threshold"),
            dict(common,levels=levels,groups=stats),
            dict(common,frames=traj,matching_rule="maximum carton score among decoded boxes with IoU >= 0.50 against independent visible target box")]

def format_base(fig,title,subtitle):
    fig.text(.045,.968,"Historical controls  |  "+title,ha="left",va="top",fontsize=17,weight="bold")
    fig.text(.045,.925,subtitle,ha="left",va="top",fontsize=10,color=GRAY)
    fig.text(.045,.047,TAG1,fontsize=8,color=GRAY,va="center")
    fig.text(.045,.024,TAG2,fontsize=8,color=GRAY,va="center")

def plot(index,data):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from matplotlib.lines import Line2D
    from matplotlib.ticker import PercentFormatter
    if index==0:
        fig,axs=plt.subplots(3,4,figsize=(13.5,9),gridspec_kw={"height_ratios":[1,1,1.03]})
        fig.subplots_adjust(left=.09,right=.91,top=.845,bottom=.114,wspace=.095,hspace=.18)
        format_base(fig,"Wrist RGB-D and independent projection","Four original archived exposures. Rows share camera coordinates within each panel type.")
        dcm=plt.get_cmap("viridis").copy()
        dcm.set_over("#dedede");dcm.set_bad("black")
        for j,r in enumerate(data["frames"]):
            p=Path(r["rgb_ref"]);dz=Path(r["depth_ref"])
            assert digest(p)==r["rgb_sha256"] and digest(dz)==r["depth_sha256"]
            img=np.array(Image.open(p).convert("RGB"));z=np.load(dz,allow_pickle=False)
            axs[0,j].imshow(img,interpolation="nearest");axs[0,j].set_axis_off()
            axs[0,j].set_title(f"f{r['frame_id']}   |   {r['fov']:.1%} in view",fontsize=11)
            im=axs[1,j].imshow(np.ma.masked_invalid(z),cmap=dcm,vmin=.03,vmax=.35,interpolation="nearest")
            axs[1,j].set_axis_off()
            ax=axs[2,j];ax.add_patch(Rectangle((-.5,-.5),653,489,fill=False,edgecolor=GRAY,lw=1.3))
            x0,y0,x1,y1=r["projected_bbox_xyxy"]
            ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,edgecolor=GOLD,lw=2))
            ax.set(xlim=(-5,658),ylim=(780,-40),aspect="equal",xlabel="u (px)");ax.set_xticks([0,325,652])
            if j==0:ax.set_ylabel("v (px)")
            else:ax.set_yticklabels([])
            ax.set_yticks([0,489,759]);ax.tick_params(labelsize=8)
        cb=fig.colorbar(im,cax=fig.add_axes([.923,.452,.009,.116]),extend="max")
        cb.set_ticks([.03,.19,.35]);cb.ax.tick_params(labelsize=8);cb.set_label("Depth (m)",fontsize=8)
        fig.text(.043,.73,"Raw RGB",rotation=90,va="center",fontsize=10)
        fig.text(.043,.51,"Depth",rotation=90,va="center",fontsize=10)
        fig.text(.043,.237,"Projection",rotation=90,va="center",fontsize=10)
        fig.text(.91,.047,"Gray = image bounds    Orange = projected box",fontsize=8,color=GRAY,ha="right")
    elif index==1:
        fig,ax=plt.subplots(figsize=(11,6.5));fig.subplots_adjust(left=.10,bottom=.17,top=.83,right=.95)
        format_base(fig,"Decoded carton scores across all candidates","Survival curves count decoded rows above each score. Exposure groups come from the same trajectory.")
        x=np.array(data["thresholds"])
        for g,color,name in [("early",BLUE,"Early references"),("late",GOLD,"Approach end and contact")]:
            r=data["survival"][g];y=np.array(r["number_strictly_above"])/r["candidate_count"]
            ax.step(x[y>0],y[y>0],where="post",color=color,lw=2,label=f"{name} ({r['exposures']} frames, {r['candidate_count']:,} rows)")
        ax.set(xscale="log",yscale="log",xlabel="Carton score threshold",ylabel="Fraction of decoded rows strictly above threshold",xlim=(x.min(),1.1))
        ax.axvline(.5,color=TEAL,ls="--",label="Frozen confidence 0.50");ax.grid(alpha=.15,which="major")
        ax.legend(loc="lower left",frameon=False)
        ax.text(.98,.95,"Late controls: 0 rows pass 0.50",ha="right",va="top",transform=ax.transAxes,color=GOLD)
    elif index==2:
        fig,(ax,ax2)=plt.subplots(1,2,figsize=(12.3,6.4));fig.subplots_adjust(left=.08,right=.97,bottom=.20,top=.80,wspace=.22)
        format_base(fig,"Decoded rows and surviving exposures","Candidate counts and exposure counts use separate denominators. Every exposure contributed 6,300 decoded rows.")
        levels=data["levels"];x=np.arange(len(levels))
        for sign,(g,color,name) in enumerate([("early",BLUE,"Early (n=4)"),("late",GOLD,"Late (n=14)")]):
            r=data["groups"][g];offset=(sign-.5)*.33
            v=np.array(r["rows"]);b=ax.bar(x+offset,v,width=.32,color=color,label=name)
            for xx,n in zip(x+offset,v):
                ax.text(xx,max(.82,n)*1.22,f"{n:,}",rotation=45,ha="center",va="bottom",fontsize=8,color=color)
            fr=np.array(r["exposures_with_any"])/r["exposures"]
            b=ax2.bar(x+offset,fr,width=.32,color=color)
            for xx,n,frac in zip(x+offset,r["exposures_with_any"],fr):
                ax2.text(xx,frac+.03,f"{n}/{r['exposures']}",rotation=45,fontsize=8,ha="center",color=color)
        # Use the symlog linear region for zeros; labels give exact values.
        ax.set_yscale("symlog",linthresh=1);ax.set_ylim(0,1e6);ax.set_ylabel("Total rows or selected instances (symlog)")
        ax.legend(frameon=False,loc="upper right");ax2.set_ylim(0,1.25);ax2.set_ylabel("Exposures with at least one surviving row")
        ax2.set_yticks([0,.25,.50,.75,1]);ax2.yaxis.set_major_formatter(PercentFormatter(1))
        for aa in (ax,ax2):
            aa.set_xticks(x,levels,rotation=20,ha="right");aa.grid(axis="y",alpha=.15)
    else:
        fig,ax=plt.subplots(figsize=(11.2,6.4));fig.subplots_adjust(left=.10,right=.95,bottom=.17,top=.82)
        format_base(fig,"In-frame projection and target-matched carton score","Match criterion: intersection-over-union ≥ 0.50 with the independently scored visible target box.")
        for r in data["frames"]:
            x=r["full_projection_fraction"];y=r["matched_max_score"];early=r["group"]=="early"
            ax.scatter(x,y,c=BLUE if early else GOLD,edgecolor="white",linewidth=.45,s=52,alpha=.85)
            if early:
                offset={303:(-28,-14),304:(1,-18),411:(3,-12),975:(-28,-6)}[r["frame_id"]]
                ax.annotate(f"f{r['frame_id']}",(x,y),xytext=offset,textcoords="offset points",fontsize=8)
        late=[r for r in data["frames"] if r["group"]=="late"];r=late[0]
        ax.annotate("14 late exposures overlap here",(r["full_projection_fraction"],r["matched_max_score"]),xytext=(18,17),textcoords="offset points",fontsize=10,color=GOLD,arrowprops=dict(arrowstyle="-",color=GOLD))
        ax.axhline(.50,color=TEAL,ls="--",lw=1.2);ax.text(.35,.63,"Frozen confidence 0.50",fontsize=9,color=TEAL)
        ax.set(yscale="log",xlim=(.15,1.05),ylim=(2e-7,2.5),xlabel="Fraction of full projected area inside image",ylabel="Highest target-matched carton score")
        ax.xaxis.set_major_formatter(PercentFormatter(1));ax.grid(alpha=.16)
    return fig

def render(root,out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ret={}
    for n in ("numerical_sources","thesis_png","thesis_pdf"):(out/n).mkdir(parents=True,exist_ok=True)
    for idx,(key,payload) in enumerate(zip(KEYS,source(root))):
        n=out/"numerical_sources"/(key+".json");write_json(n,payload)
        fig=plot(idx,json.loads(n.read_text()))
        p=out/"thesis_png"/(key+".png");f=out/"thesis_pdf"/(key+".pdf")
        fig.savefig(p,dpi=165);fig.savefig(f,metadata={"CreationDate":None,"ModDate":None});plt.close(fig)
        ret.update({str(q.relative_to(out)):digest(q) for q in (n,p,f)})
    return ret

def main(root):
    out=root/"figures"
    with tempfile.TemporaryDirectory(dir=root/"audit",prefix="detector_fig_") as temp:
        tmp=Path(temp)
        os.environ["MPLCONFIGDIR"]=str(tmp/"mplcache")
        hashes=render(root,out);again=render(root,tmp/"repeat")
        assert hashes==again
    write_json(root/"results/historical_figure_manifest.json",dict(scope=TAG1,protocol=TAG2,
        generator="source_snapshot/detector_history_figures.py",generator_sha256=digest(Path(__file__).resolve()),
        frozen_p0_sha256=digest(root/"audit/detector_p0_receipt.json"),physical_source_groups=1,formal_ab_evidence=False,
        files=hashes,independently_rebuilt=len(hashes)))
    print("Identical rebuilds:",len(hashes))
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--root",required=True,type=Path)
    main(p.parse_args().root.resolve())
