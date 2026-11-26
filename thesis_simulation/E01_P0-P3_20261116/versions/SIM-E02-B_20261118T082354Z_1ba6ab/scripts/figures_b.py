"""Build reproducible SIM-E02-B figures and an indexed scene screenshot from verified records."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image

from study_b import D, E01, E02A, F, R, load, require, rows, save, sha

FROZEN = datetime(2000,1,1,tzinfo=timezone.utc)
FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
STATES = ("none","left_only","right_only","bilateral")
STATE_CN = ("无接触","仅左","仅右","双侧")
LEFT, RIGHT = "#087e92", "#c25f3c"
P1 = R/"p1_final_coverage.json"
P1V = R/"p1_final_vision_coverage.json"
PILOT = R/"p1_pilot_coverage.json"
REFINE = R/"p1_refine_coverage.json"
SPLIT = R/"split_and_shortcut_audit.json"
MULTI = R/"multimodal_validation.json"
VISION = R/"vision"


class Study:
    def __init__(self,root,out,plt):
        self.root,self.out,self.plt=root,out,plt
        self.memo={}
        self.hashes={}
        self.index=[]
        self.refs={}
        self.trials=set()
        self.final={**load(root/P1), **(load(root/P1V) if (root/P1V).is_file() else {})}
        self.multi=load(root/MULTI)
        self.good={t:r for t,r in self.final.items() if t in self.multi["trials"]}
        self.contact=[t for t,r in self.good.items() if r["signed_right_minus_left_s"] is not None]
        self.release=next((t for t,r in self.good.items() if "contact_loss_0" in r["loss_recovery_evidence"]),None)

    def relative(self,p):
        return str(p.relative_to(self.root)) if self.root in p.parents else str(p)

    def src(self,p,role,trial=None):
        p=(self.root/p).resolve(strict=True)
        if p not in self.hashes:
            self.hashes[p]=sha(p)
        self.refs.setdefault(p,set()).add(role)
        if trial:
            self.trials.add(trial)
        return p

    def read(self,p,role,trial=None):
        a=self.src(p,role,trial)
        if a not in self.memo:
            self.memo[a]=rows(a) if a.suffix==".jsonl" else load(a)
        return self.memo[a]

    def p1(self,role):
        a=self.read(P1,role)
        return {**a, **(self.read(P1V,role) if (self.root/P1V).is_file() else {})}

    def phys(self,t):
        return self.read(D/"physics_truth"/t/"steps.jsonl","MuJoCo 实际推进",t)

    def vis(self,t):
        return self.read(VISION/(t+"_frames.jsonl"),"冻结 YOLO 调用、实际 RGB-D 与离线几何评估",t)

    def tactile(self,t,branch,fd):
        return self.read(D/"sensor_observation"/branch/t/fd,"独立抽象触觉与因果对齐",t)

    def image(self,p,role,trial=None):
        with Image.open(self.src(Path(p),role,trial)) as im:
            return np.asarray(im.convert("RGB"))

    def view(self,t,like):
        path=D/"annotations"/t/"frames.jsonl"
        frames=self.read(path,"真值采样帧索引",t)
        state=next((r for r in frames if r.get("events") and like in r["events"]),None)
        return state or frames[0]

    def grid(self,ax,x=None,y=None):
        ax.grid(alpha=.22,lw=.6)
        if x:
            ax.set_xlabel(x)
        if y:
            ax.set_ylabel(y)

    def decorate(self,ax,t,window=(-.22,.55)):
        row=self.good[t]
        origin=min(row["events"][f"{side}_first_contact"][0]["timestamp_sim"] for side in ("left","right"))
        for side,color in (("left",LEFT),("right",RIGHT)):
            stamp=row["events"][f"{side}_first_contact"][0]["timestamp_sim"]
            ax.axvline(stamp-origin,color=color,alpha=.7,ls=":",lw=1)
        ax.set_xlim(window)
        return origin

    def fig1(self):
        p=self.p1("正式物理条件与事件")
        leaders={}
        for t in self.contact:
            leaders.setdefault(p[t]["contact_order"],t)
        choice=[leaders[k] for k in ("left_first","right_first","near_simultaneous") if k in leaders]
        if self.release and self.release not in choice:
            choice.append(self.release)
        fig,axes=self.plt.subplots(2,max(2,len(choice)),figsize=(3.5*max(2,len(choice)),6),squeeze=False)
        for ax in axes.flat:
            ax.axis("off")
        for i,t in enumerate(choice):
            s=self.view(t,"bilateral_first_contact")
            a=axes[:,i]
            a[0].imshow(self.image(s["scene_path"],"物理状态重放全局图",t))
            a[1].imshow(self.image(s["rgb_path"],"固定腕部相机 RGB",t))
            a[0].set_title(t+f"\n{p[t]['contact_order']} · {s['timestamp_sim']:.3f} s",fontsize=10)
        return fig,"接触顺序工况对比","上排是外部示意相机，下排是预测器使用的固定腕部相机。显示首次双侧接触附近的真实推进状态。"

    def fig2(self):
        fig,axes=self.plt.subplots(len(self.contact),1,figsize=(10,max(4,2.05*len(self.contact))),squeeze=False)
        self.p1("正式事件时间")
        for ax,t in zip(axes[:,0],self.contact):
            rr=self.phys(t)
            origin=self.decorate(ax,t)
            x=np.array([r["timestamp_sim"]-origin for r in rr])
            keep=(x>=-.25)&(x<=.6)
            for side,color in (("left",LEFT),("right",RIGHT)):
                z=np.array([r[side+"_contact_force_gt"] for r in rr])
                ax.plot(x[keep],z[keep],label=side,color=color,lw=1.25)
            ax.set_title(t+f"  ·  右减左 {self.good[t]['signed_right_minus_left_s']*1e3:+.0f} ms",fontsize=10,loc="left")
            self.grid(ax,y="正法向力 / N")
        axes[0,0].legend(loc="upper left",frameon=False,ncol=2)
        axes[-1,0].set_xlabel("自首次指侧接触起计 / s")
        return fig,"左右接触事件时间线","虚线是冻结接触判据在保存的动力学记录上的触发时刻。"

    def fig3(self):
        fig,axes=self.plt.subplots(len(self.contact),1,figsize=(10,max(4,2.05*len(self.contact))),squeeze=False)
        for ax,t in zip(axes[:,0],self.contact):
            rr=self.tactile(t,"nominal","tactile_samples.jsonl")
            origin=self.decorate(ax,t)
            x=np.array([r["timestamp_sim"]-origin for r in rr])
            keep=(x>=-.25)&(x<=.6)
            for side,color in (("left",LEFT),("right",RIGHT)):
                y=np.array([r["tactile_observation"]["virtual_tactile_"+side] for r in rr])
                ax.step(x[keep],y[keep],where="post",label=side,color=color,lw=1.3)
            ax.set_title(t,fontsize=10,loc="left")
            ax.set_ylim(-.04,1)
            self.grid(ax,y="无量纲响应")
        axes[0,0].legend(loc="upper left",frameon=False,ncol=2)
        axes[-1,0].set_xlabel("自首次指侧接触起计 / s")
        return fig,"左右抽象触觉响应","100 Hz 仿真采样，每侧一个抽象响应。参考尺度 0.30 N，观测值无量纲。"

    def fig4(self):
        fig,axs=self.plt.subplots(3,1,figsize=(10,7),sharex=True)
        if not self.release:
            axs[0].text(.5,.5,"已采集正式试次缺失接触丢失和重获",ha="center",transform=axs[0].transAxes)
            return fig,"接触丢失与重获","正式试次覆盖缺口。"
        t=self.release
        seq=self.phys(t)
        event=self.good[t]["loss_recovery_evidence"]
        xmin=event["contact_loss_0"]["timestamp_sim"]-.7
        xmax=event["contact_recovery_0"]["timestamp_sim"]+.75
        seq=[r for r in seq if xmin<=r["timestamp_sim"]<=xmax]
        x=[r["timestamp_sim"] for r in seq]
        for k,color in (("left",LEFT),("right",RIGHT)):
            axs[0].plot(x,[r[k+"_contact_force_gt"] for r in seq],label=k,color=color)
        axs[1].plot(x,[r["gripper_opening_m"]*1000 for r in seq],color="#495d78",label="实测")
        axs[1].plot(x,[(r["gripper_command"][1]-r["gripper_command"][0])*1000 for r in seq],color="#a57c53",ls="--",label="指令")
        points=np.asarray([r["object_position_in_grasp_reference_gt_m"] for r in seq])
        axs[2].plot(x,np.linalg.norm(points-points[0],axis=1)*1000,color="#5a668f")
        for ax,z in zip(axs,("正法向力 / N","夹爪开口 / mm","物体相对位移 / mm")):
            for k,e in event.items():
                ax.axvline(e["timestamp_sim"],color=RIGHT if "loss" in k else LEFT,ls=":",lw=1.4)
            self.grid(ax,y=z)
        axs[0].legend(frameon=False,ncol=2)
        axs[1].legend(frameon=False,ncol=2)
        axs[-1].set_xlabel("仿真时间 / s")
        return fig,"受控释放与重新闭合",f"{t}。右色线为双侧接触完全丢失，左色线为重新接触。物体位移为离线真值。"

    def fig5(self):
        sentinel=self.read(VISION/"static_frozen_sentinel.json","真实执行的 CARTON-01 静态基准推理")
        control=sentinel["rows"][0]
        best=None
        negative=None
        for t in self.good:
            rr=self.vis(t)
            if not negative:
                negative=next(((t,r) for r in rr if r["native_failure_or_status"]=="native_miss_despite_visible_pixels"),None)
            if not best:
                best=next(((t,r) for r in rr if r["target_prediction_agrees"] and r["arm_speed_norm_rad_s"]>.005),None)
        fig,axs=self.plt.subplots(1,3,figsize=(12,4))
        for ax in axs:
            ax.axis("off")
        axs[0].imshow(self.image(control["source_rgb"],"静态 A RGB 测试正对照"))
        axs[0].set_title(f"历史静态 A · 冻结模型置信度 {control['confidence']:.3f}",fontsize=10)
        for ax,pair,title in ((axs[1],best,"实际动态预测"),(axs[2],negative,"有几何像素的动态漏检")):
            if pair is None:
                ax.text(.5,.5,"未获得该工况",ha="center",va="center",transform=ax.transAxes)
                continue
            t,r=pair
            image=self.image(r["rgb_path"],"实际动态腕部 RGB",t).copy()
            if r["prediction_mask_path"] and "漏检" not in title:
                mask=np.load(self.src(Path(r["prediction_mask_path"]),"冻结模型预测掩码",t),allow_pickle=False)
                image[mask]=np.uint8(image[mask]*.62+np.array([34,188,156])*.38)
            ax.imshow(image)
            ax.set_title(f"{title}\n{t} · {r['time_s']:.3f} s",fontsize=10)
        return fig,"冻结模型静态和动态正负证据","静态 A 是历史基准。可用动态正样本须来自当前受约束物理推进和冻结预测器。"

    def fig6(self):
        fig,axs=self.plt.subplots(len(self.good),1,figsize=(11,max(5,1.8*len(self.good))),squeeze=False)
        for ax,t in zip(axs[:,0],self.good):
            rr=[r for r in self.vis(t) if r["regular_sample"]]
            x=[r["time_s"] for r in rr]
            ax.plot(x,[r["fov_coverage"] for r in rr],color="#50798c",lw=1.2,label="视场覆盖 GT")
            ax.plot(x,[float(r["rgbd_present"]) for r in rr],color="#a5915c",lw=1,ls="--",label="RGB-D 可读")
            for outcome, color,mark,y in (("detected","#23956f","o",.14),("no_detection",RIGHT,"x",.11),
                                        ("inference_error","#822b78","s",.2)):
                slots=[r["time_s"] for r in rr if r["detection_status"]==outcome]
                ax.scatter(slots,[y]*len(slots),s=15,color=color,marker=mark,label=outcome)
            ax.set_title(t,loc="left",fontsize=9)
            ax.set_ylim(-.05,1.12)
            self.grid(ax,y="比例／状态")
        axs[0,0].legend(loc="lower right",frameon=False,ncol=5,fontsize=8)
        axs[-1,0].set_xlabel("仿真时间 / s")
        return fig,"规则 RGB-D、视场和 YOLO 状态","未调度帧不绘制预测点，视场覆盖真值只用于离线评价。"

    def fig7(self):
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.8),sharex=False)
        self.read(MULTI,"多模态校验和传感分支")
        self.p1("正式接触和观察区段")
        trial=next((t for t,v in self.multi["trials"].items() if "assumed_rgbd_delay" in v["branches"]),
                   self.release or self.contact[0])
        for name,color in (("nominal",LEFT),("delay30","#796897"),("drop_burst",RIGHT),
                           ("assumed_rgbd_delay","#7b9952"),("assumed_local_depth_missing","#5d7887")):
            if name not in self.multi["trials"][trial]["branches"]:
                continue
            rr=[r for r in self.tactile(trial,name,"camera_aligned.jsonl") if r["regular_sample"]]
            x=np.asarray([r["timestamp_sim"] for r in rr])
            v=[r["sensor_observation"]["visual_observation"] for r in rr]
            q=[r["sensor_observation"]["tactile_observation"]["quality"] for r in rr]
            t=np.asarray([f["sample_age"] if f["sample_age"] is not None else np.nan for f in q])
            if name in ("nominal","delay30","drop_burst"):
                axs[0].plot(x,t*1000,label=name,color=color,lw=1.2)
                invalid=np.asarray([f["missing"] for f in q],dtype=bool)
                axs[0].scatter(x[invalid],np.full(invalid.sum(),-4),color=color,marker="x",s=15)
            if name in ("nominal","assumed_rgbd_delay","assumed_local_depth_missing"):
                axs[1].plot(x,[f["depth_valid_ratio"] if f["depth_valid_ratio"] is not None else np.nan for f in v],
                            color=color,marker=".",lw=.8,ms=4,label=name)
        axs[0].axhline(40,color="#627686",ls=":",label="触觉最大帧龄")
        axs[1].set_ylim(-.05,1.08)
        if not axs[1].has_data() or not any(any(np.isfinite(y) for y in ln.get_ydata()) for ln in axs[1].lines):
            axs[1].text(.5,.5,"目标视觉观测始终不可用，目标深度质量为空",ha="center",transform=axs[1].transAxes)
        for ax,y in zip(axs,("触觉帧龄 / ms","预测掩码内有效深度比例")):
            self.grid(ax,"仿真时间 / s",y)
            ax.legend(frameon=False,loc="best",ncol=4,fontsize=8)
        return fig,"视觉与触觉的质量变化",f"{trial}。叉号标记缺测，缺失的目标深度比例保留为空。时序故障和固定区域深度缺失是仿真假设。"

    def fig8(self):
        table=self.p1("正式物理状态覆盖")
        fig,axs=self.plt.subplots(1,3,figsize=(13,max(4,.6*len(self.good)+2)))
        fields=(("physical_sample_count_seconds","物理持续时间 / s"),("potential100hz_samples","100 Hz 样本"),
                ("regular15hz_samples","15 Hz 规则帧"))
        for ax,(name,label) in zip(axs,fields):
            a=np.array([[table[t]["physical_state_coverage"][s][name] for s in STATES] for t in self.good])
            ax.imshow(np.log10(a+1),aspect="auto",cmap="Blues")
            for y in range(a.shape[0]):
                for x in range(a.shape[1]):
                    fmt=f"{a[y,x]:.3f}" if name=="physical_sample_count_seconds" else str(int(a[y,x]))
                    ax.text(x,y,fmt,ha="center",va="center",color="white" if np.log10(a[y,x]+1)>.65*np.log10(a.max()+1) else "#253b4a")
            ax.set_xticks(range(len(STATES)),STATE_CN)
            ax.set_yticks(range(len(self.good)),list(self.good) if ax is axs[0] else [])
            ax.set_title(label,fontsize=11)
        return fig,"接触侧别状态覆盖","每格为同一完整物理试次的计数，短时样本与相邻帧具有轨迹内相关性。"

    def fig9(self):
        split=self.read(SPLIT,"完整物理试次划分和捷径诊断")
        fig,axs=self.plt.subplots(1,2,figsize=(12,4.5),gridspec_kw={"width_ratios":[1.45,1]})
        grp=list(split["groups"].values())
        labels=[" / ".join(g["trial_ids"]) for g in grp]
        top=[sum(g["regular_contact_counts"].values()) for g in grp]
        axs[0].barh(labels,top,color="#187f92")
        self.grid(axs[0],"规则帧数量")
        axs[0].set_title(f"{len(grp)} 个完整物理源组")
        v=split["shortcut_audit_new_trials"]["regular"]
        keys=("command_only_1um_bins","opening_only_0p1mm_bins","command_and_opening","absolute_physics_step_only")
        vals=[v[k]["row_majority_fit_upper_bound"] if v[k]["row_majority_fit_upper_bound"] is not None else 0 for k in keys]
        axs[1].barh(["仅指令","仅开口","指令＋开口","仅绝对物理步"],vals,color="#ba6246")
        axs[1].set_xlim(0,1)
        self.grid(axs[1],"同源拟合上界")
        return fig,"物理源组划分和模型捷径","诊断折按源组互斥。拟合上界来自同源分箱统计，未训练模型。"

    def fig10(self):
        a=self.read(PILOT,"预冻结第一轮物理证据")
        b=self.read(REFINE,"预冻结受限细化证据")
        self.p1("正式试次事件、保护状态和缺失量")
        fig,axs=self.plt.subplots(1,2,figsize=(11,5))
        failed=Counter(r["status"] for r in list(a.values())+list(b.values()))
        axs[0].bar(list(failed),list(failed.values()),color="#637f91")
        axs[0].tick_params(axis="x",rotation=12)
        self.grid(axs[0],y="探索试次数")
        outcomes=Counter()
        for t in self.good:
            outcomes.update(r["native_failure_or_status"] for r in self.vis(t) if r["regular_sample"])
        if outcomes:
            axs[1].barh(list(outcomes),list(outcomes.values()),color="#b76a47")
        self.grid(axs[1],"正式规则视觉帧数")
        axs[0].set_title("守卫通过与失败记录")
        axs[1].set_title("视觉证据和覆盖缺口")
        return fig,"试次和失败记录","图表分别保留探索阶段物理结果与正式采集的预测状态。未获得的观测详见验收报告。"

    def write(self):
        require(self.contact,"No guarded contact conditions for thesis plots")
        for i in range(1,11):
            self.refs={}
            self.trials=set()
            self.src(Path(__file__).resolve(),"图表生成脚本")
            self.src(E02A/"configs/abstract_tactile_v1.json","沿用的触觉模型及故障参数")
            for config in sorted((self.root/"configs").glob("*.json")):
                self.src(config,"冻结条件与研发参数")
            for script in ("run_physics_b.py","render_scene_b.py","vision_e02b.py","multimodal_b.py"):
                p=self.root/"scripts"/script
                if p.is_file():
                    self.src(p,"隔离试次／观测处理")
            self.src(E01/"models/SIM_E01/carton_nominal/physics_config.json","冻结机器人与碰撞保护配置")
            fig,title,note=getattr(self,f"fig{i}")()
            for t in sorted(self.trials):
                p=D/"physics_truth"/t/"steps.jsonl"
                if (self.root/p).is_file():
                    self.src(p,"该图溯源的原始密集物理推进",t)
                    self.src(D/"physics_truth"/t/"trial_config.json","该图试次的初始条件与模型",t)
            fig.suptitle(f"{i:02d}  {title}",fontsize=15)
            fig.text(.5,.015,note+"\n来源为 SIM-E02-B 的 simulation-derived 记录及明确标注的历史对照。",ha="center",fontsize=8.9)
            fig.tight_layout(rect=(.02,.115,.98,.94))
            outs=[]
            for fmt in ("png","pdf"):
                dst=self.out/("thesis_"+fmt)
                dst.mkdir(parents=True,exist_ok=True)
                p=dst/(f"figure_{i:02d}."+fmt)
                require(not p.exists(),"Figure output already exists")
                md=dict(Software="SIM-E02-B") if fmt=="png" else dict(Creator="SIM-E02-B",CreationDate=FROZEN,ModDate=FROZEN)
                fig.savefig(p,dpi=155,metadata=md)
                outs.append(dict(path=self.relative(p),sha256=sha(p)))
            self.plt.close(fig)
            self.index.append(dict(figure_id=f"SIM-E02-B-F{i:02d}",title=title,caption=note,trials=sorted(self.trials),
                outputs=outs,sources=[dict(path=self.relative(p),sha256=self.hashes[p],roles=sorted(roles))
                                      for p,roles in sorted(self.refs.items())]))
        save(self.out/"figure_index.json",dict(figures=self.index,images=2*len(self.index)))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    opt=p.parse_args()
    root=opt.root.resolve(strict=True)
    out=(opt.out or root/F).resolve()
    with tempfile.TemporaryDirectory(prefix="mpl-",dir=Path.cwd()) as conf:
        os.environ["MPLCONFIGDIR"]=conf
        import matplotlib
        matplotlib.use("Agg")
        from matplotlib import font_manager
        import matplotlib.pyplot as plt
        font_manager.fontManager.addfont(str(FONT))
        plt.rcParams.update({"font.family":font_manager.FontProperties(fname=str(FONT)).get_name(),
                             "pdf.fonttype":42,"axes.unicode_minus":False})
        Study(root,out,plt).write()


if __name__=="__main__":
    main()
