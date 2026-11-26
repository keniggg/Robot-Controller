"""Rebuild five paper panels solely from saved numerical sources."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


TAG = "offline causal replay  •  simulation-derived  •  same physical source  •  paired scheduling comparison"
TEAL, ORANGE, BLUE, GREY = "#00726e", "#bd5725", "#355e91", "#68727c"
NAMES = ["F01_schedule_and_age", "F02_anchor_and_gate", "F03_contact_mask_score",
         "F04_causal_coobservation", "F05_schedule_cost"]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_csv(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def numbers(items,*fields):
    return {k:[None if r[k] in ("", None) else float(r[k]) for r in items] for k in fields}


def yes(value):
    assert value in ("True","False")
    return value=="True"


def collect(root):
    ev=load_csv(root/"results/paired_exposure_evaluation.csv")
    touch=load_csv(root/"tactile_alignment/original_tactile_timeline.csv")
    s=json.loads((root/"results/paired_summary.json").read_text())
    srcs=[]
    ax={}
    detail={}
    metric={}
    for b in ("A","B"):
        rows=[r for r in ev if r["method"]=="V1" and r["branch"]==b]
        ax[b]={**numbers(rows,"sim_s","anchor_age_s"),"anchors":[float(r["sim_s"]) for r in rows if yes(r["new_anchor"])],
               "extra":[float(r["sim_s"]) for r in rows if yes(r["extra_scheduled"])]}
        for m in ("V1","V2"):
            rr=[r for r in ev if r["method"]==m and r["branch"]==b and int(r["frame_id"])>=1391]
            detail[b+m]={**numbers(rr,"frame_id","sim_s"),**{k:[yes(r[k]) for r in rr] for k in ("new_anchor","m3_update","available")},
                          "q2":[r["q2"] for r in rr],"q1":[r["q1"] for r in rr]}
            metric[b+m]=numbers([r for r in rr if r["contact"]],"frame_id","iou","tp","fp","fn")
    srcs.extend((ax,detail,metric))
    decisions=load_csv(root/"tactile_alignment/contact_decisions.csv")
    stages=("current_mask_and_nonzero","gate_allowed_and_nonzero","current_iou_pass_and_nonzero","qualified")
    pair={k:{**numbers(rr,"decision_sim_s","interval_end_s"),**{j:[yes(r[j]) for r in rr] for j in stages}}
          for k,rr in ((b+m,[r for r in decisions if r["branch"]==b and r["method"]==m]) for b in ("A","B") for m in ("V1","V2"))}
    start=min(float(r["decision_sim_s"]) for r in decisions)-.12
    end=max(float(r["decision_sim_s"]) for r in decisions)+.05
    srcs.extend((dict(pairs=pair,samples=numbers([r for r in touch if start<=float(r["delivery_time_s"])<=end],"delivery_time_s","left","right")),
                 s["branches"]))
    return srcs


def box(ax,title,xlabel="",ylabel=""):
    ax.set_title(title,loc="left",fontsize=11,weight="semibold",pad=7)
    if xlabel: ax.set_xlabel(xlabel)
    if ylabel: ax.set_ylabel(ylabel)
    ax.spines[["top","right"]].set_visible(False)
    ax.grid(axis="y",color="#dce1e6",linewidth=.65)
    ax.set_axisbelow(True)


def plot_fig(k,data):
    if k==0:
        fig,axs=plt.subplots(2,1,figsize=(9.5,5.6),gridspec_kw={"height_ratios":[2.3,1]},sharex=True)
        for b,style,col in (("A","-",BLUE),("B","--",ORANGE)):
            axs[0].plot(data[b]["sim_s"],data[b]["anchor_age_s"],style,color=col,lw=1.6,label=b)
            y=0 if b=="A" else 1
            axs[1].scatter(data[b]["anchors"],np.full(len(data[b]["anchors"]),y),marker="|",s=42,color=col)
            for x in data[b]["extra"]:
                for ax in axs: ax.axvline(x,color=TEAL,linestyle=":",lw=1.5)
                axs[1].scatter([x],[y],marker="D",s=35,color=TEAL,label="Extra YOLO call",zorder=3)
        box(axs[0],"Age since the last accepted detector exposure",ylabel="Simulation age (s)")
        axs[0].legend(title="Schedule",ncols=2,loc="upper left")
        box(axs[1],"Accepted anchors and the additional detection","Simulation time (s)")
        axs[1].set_yticks([0,1],["A","B"]);axs[1].set_ylim(-.65,1.65)
        if data["B"]["extra"]: axs[1].legend(loc="upper left")
        title="Detector scheduling across the recorded trajectory"
    elif k==1:
        fig,axs=plt.subplots(2,2,figsize=(10.4,6.2),sharex=True,sharey=True)
        for ax,key in zip(axs.flat,("AV1","BV1","AV2","BV2")):
            z=data[key]; f=z["frame_id"]
            v=np.asarray([z["new_anchor"],z["m3_update"],[q=="VALID" for q in z["q1"]],
                          [q=="VALID" for q in z["q2"]],z["available"]],float)
            from matplotlib.colors import ListedColormap
            ax.imshow(v,cmap=ListedColormap(["#e1e6e8",TEAL]),aspect="auto",interpolation="nearest",vmin=0,vmax=1,
                      extent=(f[0]-.5,f[-1]+.5,4.5,-.5))
            ax.set_yticks(range(5),["New anchor","Current M3 update","Q1 = VALID","Q2 = VALID","Usable mask"])
            ax.set_title(key[0]+"  /  "+key[1:],loc="left",fontsize=11)
            ax.set_xlabel("Original exposure ID");ax.tick_params(labelleft=True)
        title="Approach endpoint through contact  |  colored cells satisfy the condition"
    elif k==2:
        fig,axs=plt.subplots(2,2,figsize=(10,6.1))
        for ax,(field,label) in zip(axs.flat,(("iou","Intersection over union"),("tp","True positives (px)"),("fp","False positives (px)"),("fn","False negatives (px)"))):
            for n,(key,col,mark) in enumerate((("AV1",BLUE,"o"),("BV1",ORANGE,"s"),("AV2",TEAL,"^"),("BV2","#7a487b","d"))):
                v=data[key]
                ax.plot(np.asarray(v["frame_id"])+(n-1.5)*.105,v[field],ls="none",marker=mark,markersize=4,color=col,label=key[0]+"/"+key[1:])
            if field=="iou": ax.axhline(.5,color=GREY,lw=1,ls="--",label="0.50 criterion")
            box(ax,label,"Original contact exposure");ax.ticklabel_format(axis="y",useOffset=False)
            ax.set_xticks([1411,1414,1417,1420,1423]); ax.ticklabel_format(axis="x",useOffset=False)
        axs[0,0].legend(fontsize=7,ncols=3,loc="best")
        title="Contact mask accuracy  |  paired symbols offset within each exposure"
    elif k==3:
        fig,axs=plt.subplots(3,1,figsize=(10.5,7.3),gridspec_kw={"height_ratios":[1.2,1,1]})
        samples=data["samples"]
        for label,col in (("left",BLUE),("right",ORANGE)):
            axs[0].plot(samples["delivery_time_s"],samples[label],color=col,marker=".",ms=3,label=label.capitalize())
        box(axs[0],"Sealed abstract tactile deliveries",ylabel="Abstract response")
        axs[0].legend(ncols=2)
        for ax,b in zip(axs[1:],("A","B")):
            from matplotlib.colors import ListedColormap
            vals=[]
            labs=[]
            for method in ("V1","V2"):
                v=data["pairs"][b+method];times=v["decision_sim_s"]
                for n,name in (("current_mask_and_nonzero","Internal mask"),("gate_allowed_and_nonzero","Public candidate"),
                               ("current_iou_pass_and_nonzero","IoU passes"),("qualified","Qualified")):
                    vals.append(v[n]);labs.append(method+" "+name)
            # Each mark occupies only its archived decision interval. Leave gaps empty.
            for y, row in enumerate(vals):
                for state,color in ((False,"#e1e6e8"),(True,TEAL)):
                    bands=[]
                    for t,end,flag in zip(times,v["interval_end_s"],row):
                        if bool(flag)!=state or end<=t: continue
                        if bands and abs(sum(bands[-1])-t)<1e-8:
                            bands[-1]=(bands[-1][0],end-bands[-1][0])
                        else: bands.append((t,end-t))
                    ax.broken_barh(bands,(y-.4,.8),facecolors=color)
            ax.set_ylim(7.5,-.5); ax.set_yticks(range(8),labs,fontsize=7)
            ax.set_title("Schedule "+b+"   |   at decisions with valid nonzero tactile",loc="left",fontsize=10)
        for ax in axs:
            ax.set_xlim(min(samples["delivery_time_s"])-.005,max(samples["delivery_time_s"])+.005)
        axs[-1].set_xlabel("Archived simulation time (s)")
        title="Causal visual and tactile overlap  |  colored cells satisfy the condition"
    else:
        fig,axs=plt.subplots(1,2,figsize=(10.5,4.9))
        branches=["A","B"]; labels=["Archived\nYOLO","Extra\nYOLO","Accounted\nYOLO"]
        x=np.arange(3)
        for n,b in enumerate(branches):
            vals=[data[b][f]["total_ms"]/1000 for f in ("archived_yolo","actual_extra_yolo","accounted_yolo")]
            bars=axs[0].bar(x+(n-.5)*.35,vals,width=.33,color=[BLUE,ORANGE][n],label=b)
            axs[0].bar_label(bars,fmt="%.2f",fontsize=8,padding=2)
        box(axs[0],"Detector time by origin",ylabel="Total seconds");axs[0].set_xticks(x,labels)
        axs[0].legend(title="Schedule",ncols=2)
        for n,(b,f,label) in enumerate((("A","archived_capture_to_consume","Original online A"),
                       ("B","modeled_capture_to_consume","B additive estimate"),("A","measured_offline_read_to_consume","A file replay"),
                       ("B","measured_offline_read_to_consume","B file replay"))):
            vals=[data[b][f][q] for q in ("median_ms","p95_ms","p99_ms","max_ms")]
            axs[1].plot(range(4),vals,ls=["-","--",":","-."][n],marker=["o","s","^","d"][n],ms=4,label=label)
        axs[1].axhline(1000/15,color=GREY,lw=1,ls=":",label="15 Hz period")
        axs[1].set_xticks(range(4),["Median","P95","P99","Max"])
        box(axs[1],"Start to consumer completion",ylabel="Milliseconds");axs[1].legend(fontsize=8)
        title="Detection work and measured or modeled latency"
    fig.suptitle(title,fontsize=14,weight="bold",x=.04,ha="left")
    fig.text(.04,.017,TAG,fontsize=9,color="#404c55")
    fig.tight_layout(rect=(.01,.045,.99,.94))
    return fig


def render(root,out):
    dirs=[out/s for s in ("thesis_png","thesis_pdf","numerical_sources")]
    for d in dirs: d.mkdir(parents=True,exist_ok=True)
    sources=collect(root)
    files=[]
    for i,(name,s) in enumerate(zip(NAMES,sources)):
        src=dirs[2]/(name+".json")
        src.write_text(json.dumps(s,allow_nan=False,separators=(",",":"))+"\n",encoding="utf-8")
        fig=plot_fig(i,json.loads(src.read_text()))
        png,pdf=(dirs[0]/(name+".png"),dirs[1]/(name+".pdf"))
        fig.savefig(png,dpi=175)
        fig.savefig(pdf,metadata={"CreationDate":None,"ModDate":None})
        plt.close(fig)
        for p in (src,png,pdf):
            files.append(dict(file=p.relative_to(out).as_posix(),sha256=digest(p)))
    return files


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    args=parser.parse_args();root=args.root
    target=root/"figures"
    first=render(root,target)
    with TemporaryDirectory(dir=target,prefix="rebuild_") as tmp:
        again=render(root,Path(tmp))
        assert first==again
    inputs=["results/paired_exposure_evaluation.csv","tactile_alignment/original_tactile_timeline.csv",
            "tactile_alignment/contact_decisions.csv","results/paired_summary.json","results/score_input_hashes.json",
            "source_snapshot/plot_paired.py"]
    (target/"figure_manifest.json").write_text(json.dumps(dict(files=first,source_hashes={p:digest(root/p) for p in inputs},
        scope=TAG,independent_rebuild="15/15 byte identical"),indent=2)+"\n",encoding="utf-8")

