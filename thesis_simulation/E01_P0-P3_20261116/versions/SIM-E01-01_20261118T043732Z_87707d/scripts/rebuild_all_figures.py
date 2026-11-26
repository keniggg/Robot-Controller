"""Rebuild SIM-E01-01 publication figures without running physics or inference."""
import argparse
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import cv2
import numpy as np

from scope import read, save, sha, verify
from package_media import (DATA, RESULT, PHASES, jsonl, csvout, frame_phase, view_id, path_for,
                           load_bgr, load_array, depth_color, contour, prediction_index, status)


BLUE="#126885"
AMBER="#c9622f"
GREEN="#267f66"
GRAY="#657282"
PURPLE="#88519b"
PALETTE={p:c for p,c in zip(PHASES,[BLUE, GREEN, "#ba9528", AMBER, PURPLE])}
DATE=datetime(2000,1,1,tzinfo=timezone.utc)
FONT=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")


def number(s):
    return float(s) if s is not None else np.nan


def tids(rows):
    return np.array([float(r["timestamp_sim"]) for r in rows])


def series(rows,field):
    return np.array([number(r.get(field)) for r in rows])


def field(rows,*keys):
    vals=[]
    for v in rows:
        for k in keys:
            if v.get(k) is not None:
                vals.append(number(v[k]))
                break
        else:
            vals.append(np.nan)
    return np.array(vals)


def picture(ax, image, title):
    ax.imshow(cv2.cvtColor(image,cv2.COLOR_BGR2RGB))
    ax.set_title(title,fontsize=9)
    ax.set_axis_off()


def empty(ax,label="unavailable"):
    ax.set_axis_off()
    ax.text(.5,.5,label,ha="center",va="center",transform=ax.transAxes,color=GRAY)


def table(ax,header,rows):
    ax.set_axis_off()
    t=ax.table(cellText=rows,colLabels=header,cellLoc="left",colLoc="left",loc="center")
    t.auto_set_font_size(False)
    t.set_fontsize(9)
    t.scale(1,1.8)
    for (i,j),cell in t.get_celld().items():
        cell.set_edgecolor("#c7d8df")
        cell.set_facecolor("#dcebf0" if i==0 else "#f5f8fa" if i%2 else "white")


class Plot:
    def __init__(self,root,out,main,trials):
        self.root=root
        self.out=out
        self.main=main
        self.trials=trials
        self.primary=trials[0]
        self.geometry={t:jsonl(root/DATA/"annotations"/t/"frames.jsonl") for t in trials}
        self.regular={t:[row for row in self.geometry[t] if row["regular_sample"]] for t in trials}
        self.metadata={t:read(root/RESULT/"statistics"/(t+"_media.json")) for t in trials}
        self.hist={}
        self.entries=[]
        self.lineage=[]
        self.used={}

    def add(self,p,role):
        p=path_for(self.root,p)
        ref=str(p.relative_to(self.root))
        self.used.setdefault(ref,set()).add(role)
        if ref not in self.hist:
            self.hist[ref]=sha(p)
        return p

    def frames(self,trial=None,regular=True):
        t=trial or self.primary
        manifest=self.add(DATA/"annotations"/t/"frames.jsonl","rendered frame index and physical state join")
        return self.regular[t] if regular else self.geometry[t]

    def meds(self,trial=None):
        t=trial or self.primary
        self.add(RESULT/"statistics"/(t+"_media.json"),"stage selection and analysis")
        self.add(RESULT/"statistics"/(t+"_phase_summary.csv"),"derived stage statistics")
        return self.metadata[t]

    def stage(self,phase):
        record=self.meds()["stage_snapshots"].get(phase)
        if record is None:
            return None
        candidates=self.frames(regular=False)
        return next(r for r in candidates if r["frame_id"]==record["frame_id"])

    def image(self,r,key="rgb_path"):
        self.add(r[key],key)
        return load_bgr(self.root,r,key)

    def depth(self,r):
        self.add(r["depth_path"],"ideal depth source")
        return load_array(self.root,r,"depth_path")

    def mask(self,r,which):
        self.add(r[which],which)
        return load_array(self.root,r,which).astype(bool)

    def detect(self,t=None):
        trial=t or self.primary
        self.add(DATA/"yolo_predictions"/trial/"predictions.jsonl","frozen offline YOLO rows")
        return prediction_index(self.root,trial)

    def tracking(self,t=None):
        trial=t or self.primary
        p=self.add(DATA/"tracking"/trial/"observations.jsonl","causal observation availability and age")
        return jsonl(p)

    def cut_markers(self,ax,rows):
        first={}
        for r in rows:
            phase=frame_phase(r)
            first.setdefault(phase,float(r["timestamp_sim"]))
        for ph,t in first.items():
            ax.axvline(t,color=PALETTE.get(ph,GRAY),lw=.65,alpha=.45,zorder=0)
        ax.set_xlabel("仿真时间 / s")
        ax.grid(alpha=.2)

    def fig1(self):
        fig,ax=plt.subplots(1,2,figsize=(12,5))
        row=self.stage("S0") or self.frames()[0]
        picture(ax[0],self.image(row,"scene_path"),"冻结 A 模型与 carton 代理")
        k=row["camera_intrinsics"]
        if isinstance(k,dict):
            text=["%.2f"%(k[x]) for x in ("fx","fy","cx","cy") if x in k]
        else:
            text=["见逐帧 K"]
        table(ax[1],["规格","值"],[
              ["腕部相机",str(row.get("camera_id","unknown_rgbd"))],
              ["RGB-D 画布",f"{self.image(row).shape[1]} × {self.image(row).shape[0]} px"],
              ["fx / fy / cx / cy"," / ".join(text)],
              ["光学坐标","x 向右，y 向下，z 向前"],
              ["相机采样设置","15 Hz"],
              ["对象物理等级","assumed"],
        ])
        return fig,"仿真平台和腕部相机","固定 A 模型腕部安装和记录内参。图片来自试次初始实际仿真状态。"

    def fig2(self):
        fig,axs=plt.subplots(1,5,figsize=(16,4))
        for ax,ph in zip(axs,PHASES):
            row=self.stage(ph)
            if row is None:
                empty(ax,ph+" unavailable")
            else:
                picture(ax,self.image(row,"scene_path"),f"{ph}  {row['timestamp_sim']:.3f} s")
        return fig,"初始观察至双侧保持","阶段依据阶段机和 MuJoCo 接触记录。截图使用实际推进状态，缺失阶段直接标注。"

    def fig3(self):
        fig,axs=plt.subplots(2,5,figsize=(16,6.8))
        for j,ph in enumerate(PHASES):
            row=self.stage(ph)
            if row is None:
                for a in axs[:,j]:
                    empty(a,ph+" unavailable")
                continue
            picture(axs[0,j],self.image(row),ph+" 腕部 RGB")
            picture(axs[1,j],depth_color(self.depth(row)),ph+" 理想深度")
        return fig,"各阶段腕部 RGB-D","深度颜色范围 0.03–0.55 m。无真实相机噪声标定。"

    def fig4(self):
        fig,axs=plt.subplots(2,5,figsize=(16,6.7))
        for j,ph in enumerate(PHASES):
            row=self.stage(ph)
            if row is None:
                for a in axs[:,j]:
                    empty(a,ph+" unavailable")
                continue
            for i,key in enumerate(("gt_projected_mask","gt_visible_mask")):
                mask=self.mask(row,key)
                ax=axs[i,j]
                ax.imshow(mask,cmap="gray",vmin=0,vmax=1)
                ax.set_title(f"{ph} {'投影' if i==0 else '可见'}  {int(mask.sum()):,} px",fontsize=9)
                ax.set_axis_off()
        return fig,"同状态无遮挡投影与实际可见域","每一列使用相同相机与动态状态。白色是当前图像内的投影或可见像素。"

    def fig5(self):
        fig,axs=plt.subplots(2,1,figsize=(11.5,6.8),sharex=True)
        for i,trial in enumerate(self.trials):
            rows=self.frames(trial)
            color=(BLUE,AMBER)[i%2]
            axs[0].plot(tids(rows),series(rows,"visibility_ratio"),label=trial,color=color,ls="-" if i==0 else "--",marker=".",ms=2)
            axs[1].plot(tids(rows),series(rows,"fov_coverage_ratio"),label=trial,color=color,ls="-" if i==0 else "--",marker=".",ms=2)
        for ax,label in zip(axs,("图内可见比例","完整投影视场覆盖率")):
            self.cut_markers(ax,self.frames())
            ax.set_ylabel(label)
            ax.set_ylim(-.05,1.05)
            if ax.has_data():
                ax.legend(frameon=False,loc="best")
        return fig,"目标可见性随抓取阶段变化","视场外区域与场景几何遮挡分别评价。分母缺失或投影边界不可验证的位置留空。"

    def fig6(self):
        fig,axs=plt.subplots(2,1,figsize=(11.5,6.8),sharex=True)
        rows=self.frames()
        t=tids(rows)
        axs[0].plot(t,series(rows,"occlusion_ratio"),color=AMBER,label="1 − 实际可见/图内投影")
        axs[0].set_ylabel("几何遮挡比例")
        axs[0].legend(frameon=False)
        keys=sorted({k for r in rows for k,value in (r.get("occlusion_sources") or {}).items()
                     if isinstance(value,(float,int)) and not isinstance(value,bool)})
        shown=0
        for i,key in enumerate(keys):
            values=np.array([number((r.get("occlusion_sources") or {}).get(key)) for r in rows])
            if np.any(np.nan_to_num(values)>0):
                axs[1].plot(t,values,label=key,lw=1.2)
                shown+=1
        if shown:
            axs[1].legend(frameon=False,ncol=2)
        else:
            axs[1].text(.5,.5,"无大于零的可归属像素计数",transform=axs[1].transAxes,ha="center")
        axs[1].set_ylabel("首遮挡者像素数")
        for ax in axs:
            self.cut_markers(ax,rows)
        return fig,"几何遮挡比例与首遮挡来源","在同状态目标单独投影上计数。出视野帧缺少图内投影时比例空缺。"

    def fig7(self):
        fig,axs=plt.subplots(1,2,figsize=(12.5,5))
        rows=self.frames()
        for ph in PHASES:
            group=[r for r in rows if frame_phase(r)==ph]
            if group:
                axs[0].scatter(series(group,"camera_object_distance_m"),
                               series(group,"projected_area_px"),s=10,alpha=.6,color=PALETTE[ph],label=ph)
        if axs[0].collections:
            axs[0].legend(frameon=False,ncol=2)
        axs[0].set(xlabel="相机到代理中心距离 / m",ylabel="图内无遮挡投影 / px")
        axs[1].plot(tids(rows),series(rows,"projected_area_px"),color=BLUE,label="无遮挡投影")
        axs[1].plot(tids(rows),series(rows,"visible_area_px"),color=GREEN,label="实际可见")
        self.cut_markers(axs[1],rows)
        axs[1].set_ylabel("面积 / px")
        axs[1].legend(frameon=False)
        return fig,"距离与投影面积","距离、姿态和视场裁切均影响无遮挡投影，图示为同一轨迹的描述性变化。"

    def fig8(self):
        fig,axs=plt.subplots(2,1,figsize=(11.5,6.6),sharex=True)
        rows=self.frames()
        t=tids(rows)
        axs[0].plot(t,series(rows,"valid_depth_ratio"),color=GREEN,label="有效深度")
        if any((r.get("depth_quality") or {}).get("support_fraction") is not None for r in rows):
            axs[0].plot(t,[number((r.get("depth_quality") or {}).get("support_fraction")) for r in rows],
                        color=BLUE,ls="--",label="支持域")
        axs[0].set_ylim(-.05,1.05)
        axs[0].set_ylabel("比例")
        axs[0].legend(frameon=False)
        quality=[r.get("depth_quality") or {} for r in rows]
        axs[1].plot(t,field(quality,"median_m","depth_median_m","median_depth_m")*1000,color=BLUE,label="深度中位数")
        axs[1].set_ylabel("可见域深度 / mm")
        for ax in axs:
            self.cut_markers(ax,rows)
        return fig,"理想深度支持与有效性","分母是目标可见域或其支持子域。理想结果只描述仿真光栅和量程规则。"

    def fig9(self):
        fig,axs=plt.subplots(2,3,figsize=(12,7.5))
        predictions=self.detect()
        frames=self.frames(regular=False)
        by={status(predictions[view_id(row)]):[] for row in frames}
        for row in frames:
            by[status(predictions[view_id(row)])].append(row)
        candidates=(by.get("detected",[])[:2]+
                    [x for x in by.get("no_detection",[]) if x.get("visible_area_px",0)>0][:3])[:5]
        for ax in list(axs.flat)[:5]:
            ax.set_axis_off()
        for ax,row in zip(list(axs.flat)[:5],candidates):
            pred=predictions[view_id(row)]
            rgb=self.image(row)
            visible=self.mask(row,"gt_visible_mask")
            rgb=contour(rgb,visible,(240,216,25))
            name=pred.get("predicted_mask_path",pred.get("yolo_predicted_mask",pred.get("predicted_mask",pred.get("mask_path"))))
            if isinstance(name,str) and name:
                self.add(name,"frozen YOLO output mask")
                if Path(name).suffix==".npy":
                    mask=np.load(path_for(self.root,name),allow_pickle=False)
                else:
                    mask=cv2.imread(str(path_for(self.root,name)),cv2.IMREAD_GRAYSCALE)>0
                rgb=contour(rgb,mask,(22,170,252))
            picture(ax,rgb,f"{frame_phase(row)}  {row['timestamp_sim']:.3f}s  {status(pred)}")
        table(axs[1,2],["状态","帧数"],[[key,len(by.get(key,[]))] for key in ("detected","no_detection","not_scheduled","inference_error")])
        return fig,"冻结 YOLO 的检测与分割","青色为仿真离线评价可见域。橙色为同帧预测轮廓。取样计划以预测台账为准。"

    def fig10(self):
        fig,axs=plt.subplots(2,1,figsize=(11.5,6.8),sharex=True)
        observations=self.tracking()
        frames=self.frames(regular=False)
        times={view_id(x):x["timestamp_sim"] for x in frames}
        state_order={"lost":0,"no_detection":0,"coasting":1,"observed":2}
        ys=[state_order.get(r.get("tracking_status",r.get("state")),-1) for r in observations]
        ts=np.array([times[view_id(r)] for r in observations])
        axs[0].step(ts,ys,where="post",color=BLUE)
        axs[0].set(yticks=[0,1,2],yticklabels=["lost","coasting","observed"],ylim=(-.25,2.25))
        age=field(observations,"observation_age","observation_age_s","age_s")
        axs[1].plot(ts,age*1000,".",color=PURPLE,ms=2)
        axs[1].set_ylabel("观测帧龄 / ms")
        if not np.any(np.isfinite(age)):
            axs[1].text(.5,.5,"观测帧龄 unavailable",transform=axs[1].transAxes,ha="center")
        for ax in axs:
            self.cut_markers(ax,frames)
        return fig,"因果视觉跟踪状态与帧龄","状态来自冻结预测和当前 RGB-D。内部保持与当帧新观测分开。"

    def fig11(self):
        fig,axs=plt.subplots(2,1,figsize=(11.5,7),sharex=True)
        rows=self.frames(regular=False)
        p=self.add(DATA/"physics_truth"/self.primary/"steps.jsonl","dense physics truth")
        dense=jsonl(p)
        ts=field(dense,"timestamp_sim","local_time_s","sim_time_s")
        for keys,label,c in [
                (("left_contact_force_gt","left_normal_force_N","left_force_n"),"左法向力",BLUE),
                (("right_contact_force_gt","right_normal_force_N","right_force_n"),"右法向力",AMBER)]:
            vals=[]
            for r in dense:
                val=next((r.get(k) for k in keys if isinstance(r.get(k),(float,int))),None)
                vals.append(number(val))
            axs[0].plot(ts,vals,label=label,color=c,lw=.8)
        axs[0].legend(frameon=False)
        axs[0].set_ylabel("MuJoCo 法向力 / N")
        axs[1].plot(tids(rows),series(rows,"visibility_ratio"),color=GREEN)
        axs[1].set_ylabel("图内可见比例")
        for ax in axs:
            self.cut_markers(ax,rows)
        return fig,"左右接触与视觉可见性","接触力来自求解器。双侧物理接触与腕部图像中的可见像素分别记录。"

    def fig12(self):
        fig,axs=plt.subplots(2,3,figsize=(12.4,7.5))
        meta=self.meds()
        cases=meta["failure_cases"]
        self.add(RESULT/"failure_cases"/self.primary/"observability_cases.json","actual failure cases")
        categories=[("geometric_partial_occlusion","图内部分遮挡"),("geometric_full_occlusion","完全几何遮挡"),
                    ("out_of_frame","出视野"),("no_detection_while_visible","目标可见但漏检"),
                    ("clip_boundary","图像边界裁切"),("inference_error","推理异常")]
        for ax,(key,label) in zip(axs.flat,categories):
            case=cases.get(key)
            if not case:
                empty(ax,label+"\nunavailable")
                continue
            source=case["source"]["rgb_path"]["path"]
            picture(ax,self.image({"rgb_path":source}),f"{label}  {case['timestamp_sim']:.3f} s")
        return fig,"观测失效及裁切案例","仅展示实际记录到的案例。几何不可见和模型未输出分属不同条件。"

    def run(self):
        entries=[]
        for i in range(1,13):
            self.used={}
            for p,role in [(Path(__file__),"figure code"),(self.root/"scripts/package_media.py","metrics and media processing"),
                           (self.root/"configs/figure_config.json","display configuration")]:
                self.add(p,role)
            self.add("scripts/physics_fov_checked.py","new physics workflow")
            self.add("scripts/render_scene.py","same-state measurement implementation")
            self.add("models/SIM_E01/carton_nominal/physics_config.json","frozen model and acquisition parameters")
            if i in (9,10,12):
                self.add("scripts/run_perception.py","frozen detector and tracker processing")
            for t in self.trials:
                self.add(DATA/"physics_truth"/t/"summary.json","source trial and dynamics manifest")
            fig,title,note=getattr(self,f"fig{i}")()
            fig.suptitle(f"图 {i:02d}   {title}",y=.96,fontsize=15)
            fig.text(.5,.022,note,ha="center",color="#445667",fontsize=9,wrap=True)
            fig.subplots_adjust(left=.06,right=.97,top=.84,bottom=.14,wspace=.32,hspace=.43)
            outputs=[]
            for fmt in ("png","pdf"):
                folder=self.out/("thesis_"+fmt)
                folder.mkdir(exist_ok=True)
                p=folder/(f"figure_{i:02d}."+fmt)
                metadata={"Software":"SIM-E01-01"} if fmt=="png" else {
                    "Creator":"SIM-E01-01","CreationDate":DATE,"ModDate":DATE}
                fig.savefig(p,dpi=170,bbox_inches="tight",pad_inches=.15,metadata=metadata)
                outputs.append({"path":str(p.relative_to(self.root)),"sha256":sha(p)})
            plt.close(fig)
            fid=f"SIM-E01-01-F{i:02d}"
            sources=[dict(path=p,sha256=self.hist[p],roles=sorted(v)) for p,v in sorted(self.used.items())]
            entries.append(dict(figure_id=fid,title=title,trials=self.trials,sources=sources,outputs=outputs))
            for source in sources:
                self.lineage.append(dict(figure_id=fid,source_path=source["path"],source_sha256=source["sha256"],
                     roles="|".join(source["roles"]),trials="|".join(self.trials),
                     script=str(Path(__file__).relative_to(self.root)),
                     config="configs/figure_config.json",outputs="|".join(o["path"] for o in outputs)))
        assert len(entries)==12
        location=self.root if self.main else self.out
        p=location/"sim_e01_figure_manifest.json"
        save(p,dict(experiment="SIM-E01-01",figures=entries,PNG_count=12,PDF_count=12,
                    figure_builder=str(Path(__file__).relative_to(self.root)),
                    fixed_pdf_metadata_utc=DATE.isoformat(),source_only=True,
                    no_sensitivity_figure="no sensitivity trial in supplied trials"))
        csvout(location/"sim_e01_data_lineage.csv",self.lineage)
        print(json.dumps({"figures":len(entries),"lineage_rows":len(self.lineage)}))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,required=True);ap.add_argument("--out",type=Path,required=True)
    ap.add_argument("--trial",action="append",required=True);ap.add_argument("--primary",action="store_true")
    args=ap.parse_args()
    root=args.root.resolve(strict=True)
    verify(root)
    out=args.out.resolve()
    out.relative_to(root)
    if out!=root/"figures/SIM_E01":
        out.mkdir()
    if (out/"thesis_png").exists() or (out/"thesis_pdf").exists():
        raise FileExistsError("use a new output folder")
    cache=root/"logs/SIM_E01"/("mpl-"+str(os.getpid()))
    cache.mkdir()
    os.environ["MPLCONFIGDIR"]=str(cache)
    import matplotlib
    matplotlib.use("Agg")
    global plt
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font_manager.fontManager.addfont(str(FONT))
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=FONT).get_name(),
                         "axes.unicode_minus":False,"pdf.fonttype":42})
    Plot(root,out,args.primary,args.trial).run()


if __name__=="__main__":
    main()
