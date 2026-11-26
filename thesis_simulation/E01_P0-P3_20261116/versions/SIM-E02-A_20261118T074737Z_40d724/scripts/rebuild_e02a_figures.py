"""Generate seven SIM-E02-A figures from archived sources without advancing physics."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import tempfile

import numpy as np

PHASES = ("S0", "S1", "S2", "S3", "S4")
COLORS = {"left": "#146d88", "right": "#b95628", "visual": "#80609a", "nominal": "#245f6d",
          "delay30": "#79579d", "drop_burst": "#c25a31", "truth": "#5b6876"}
LABELS = {
    "no_contact": "无接触", "left_only_contact": "仅左接触", "right_only_contact": "仅右接触",
    "bilateral_contact": "双侧接触", "bilateral_hold_component": "双侧保持组件", "unknown": "未知",
}
COND = {"nominal": "基线", "delay30": "假设延迟 30 ms", "drop_burst": "假设成段丢样"}
DATA = Path("datasets/SIM_E02_A")
RESULT = Path("results/SIM_E02_A")
T0 = datetime(2000, 1, 1, tzinfo=timezone.utc)
FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
SCOPE = "simulation-derived ground truth 与 abstract synthetic tactile。抽象响应为无量纲相对值。"
TRIAL = "nominal_01"
PREDECESSOR = "SIM-E01-01_20261118T043732Z_87707d"


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def jrows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def series(rows, key):
    return np.asarray([r[key] if r.get(key) is not None else np.nan for r in rows],dtype=float)


def phase(row):
    return row.get("phase", row.get("simulation_phase"))


def slot(row, name):
    return row["sensor_observation"][name] if "sensor_observation" in row else row[name]


def response(rows, side):
    return series([slot(row,"tactile_observation") for row in rows],"virtual_tactile_"+side)


def quality(rows, key):
    return series([slot(row,"tactile_observation")["quality"] for row in rows],key)


def available(rows):
    return np.asarray([bool(slot(r,"tactile_observation")["quality"]["observation_available"]) for r in rows])


def first_time(rows, predicate):
    return next((r["timestamp_sim"] for r in rows if predicate(r)),None)


def from_time(value):
    return "缺失" if value is None else f"{value:.3f} s"


class Plot:
    def __init__(self, root, out):
        self.root = root
        self.out = out
        self.prior = root.parent / PREDECESSOR
        self.inputs = {}
        self.source_hashes = {}
        self.used = {}
        self.entries = []
        self.config = json.loads((root/"configs/abstract_tactile_v1.json").read_text(encoding="utf-8"))

    def record_path(self, path):
        return str(path.relative_to(self.root)) if self.root in path.parents else str(path)

    def ref(self, path, role):
        path = (self.root/path).resolve(strict=True)
        name = self.record_path(path)
        self.used.setdefault(name, set()).add(role)
        if name not in self.source_hashes:
            self.source_hashes[name] = sha(path)
        return path

    def file(self, path, role):
        p = self.ref(path,role)
        if p not in self.inputs:
            self.inputs[p] = jrows(p)
        return self.inputs[p]

    def ground(self, trial=TRIAL):
        return self.file(DATA/"simulation_ground_truth"/(trial+".jsonl"), "physics truth readback")

    def labels(self, trial=TRIAL):
        return self.file(DATA/"research_labels"/(trial+".jsonl"),"independent research label rows")

    def obs(self, kind="tactile_samples", cond="nominal", trial=TRIAL):
        return self.file(DATA/"sensor_observation"/cond/trial/(kind+".jsonl"),
                         f"causal {kind} in condition {cond}")

    def style(self, ax, ylabel=None, xn="仿真时间 / s"):
        if ylabel:
            ax.set_ylabel(ylabel)
        if xn:
            ax.set_xlabel(xn)
        ax.grid(alpha=.19, linewidth=.55)

    def stage_marks(self, ax, rows, annotate=False):
        starts = {}
        for r in rows:
            starts.setdefault(phase(r), float(r["timestamp_sim"]))
        bounds = ax.get_xlim()
        for name,t in starts.items():
            if name in PHASES:
                ax.axvline(t, color="#b9c5cb", linestyle=":", lw=.8,zorder=0)
                if annotate and bounds[0] <= t <= bounds[1]:
                    transform=ax.get_xaxis_transform()
                    pos = .982 if name in ("S1", "S3") else 1.025
                    ax.text(t, pos, " "+name, transform=transform, va="bottom" if pos>1 else "top",
                            ha="left",color="#526a78",fontsize=8)
        return starts

    def only_contact(self, ax, ground, lower=.36, upper=.26):
        first = first_time(ground, lambda r: bool(r["left_contact_gt"] or r["right_contact_gt"]))
        x = float(ground[-1]["timestamp_sim"])
        if first is not None:
            ax.set_xlim(first-lower, x+upper)

    def draw_responses(self, ax, samples, lw=1.6, *, time_key="timestamp_sim"):
        t = series(samples,time_key)
        for side, label in (("left","左抽象响应"),("right","右抽象响应")):
            ax.step(t,response(samples,side),where="post",label=label,color=COLORS[side],lw=lw,
                    ls="-" if side=="left" else "--")
        ax.set_ylim(-.03,1.03)
        self.style(ax,"无量纲响应")

    def fig1(self):
        gt=self.ground()
        nominal=self.obs()
        labels=self.labels()
        fig, axs=plt.subplots(3,1,figsize=(12,8),gridspec_kw={"height_ratios":[1,1,.72]})
        for ax in axs[:2]:
            self.draw_responses(ax,nominal)
        axs[0].set_title("全程与任务阶段",loc="left",pad=15)
        self.stage_marks(axs[0],gt,annotate=True)
        axs[0].legend(frameon=False,ncol=2,loc="upper left")
        axs[1].set_title("首次接触至末段保持",loc="left")
        self.only_contact(axs[1],gt)
        self.stage_marks(axs[1],gt,annotate=True)
        state_order=["no_contact","left_only_contact","right_only_contact","bilateral_contact","bilateral_hold_component","unknown"]
        states=np.asarray([state_order.index(row["state_label"]) for row in labels])
        axs[2].step(series(labels,"timestamp_sim"),states,where="post",color=COLORS["truth"],lw=1.4)
        shown=sorted(set(states))
        axs[2].set(yticks=shown,yticklabels=[LABELS[state_order[k]] for k in shown])
        self.only_contact(axs[2],gt)
        self.style(axs[2])
        self.stage_marks(axs[2],gt)
        return fig,"S0–S4 交互标签与左右抽象触觉","时间线使用冻结 nominal_01。保持组件标签在连续保持门槛实际通过后才生效。"

    def fig2(self):
        gt=self.ground()
        samples=self.obs()
        fig,axs=plt.subplots(1,2,figsize=(13.2,5))
        for ax,side,label in zip(axs,("left","right"),("左侧","右侧")):
            ax.plot(series(gt,"timestamp_sim"),series(gt,side+"_contact_force_gt"),
                    color=COLORS["truth"],lw=1.25,label="MuJoCo 法向力")
            other=ax.twinx()
            other.step(series(samples,"timestamp_sim"),response(samples,side),where="post",linestyle="--",
                       color=COLORS[side],lw=1.25,label="抽象响应")
            self.only_contact(ax,gt)
            self.stage_marks(ax,gt)
            self.style(ax,"仿真接触力 / N")
            other.set_ylabel("无量纲响应",color=COLORS[side])
            other.set_ylim(-.03,1.03)
            other.tick_params(axis="y",colors=COLORS[side])
            ax.set_title(label)
            ax.legend(ax.get_lines()[:1]+other.get_lines(),["MuJoCo 法向力","抽象响应"],frameon=False,loc="upper left")
        return fig,"同侧接触法向力与抽象响应","力属于离线真值。仿真前向函数只将其转换为同侧的一个抽象响应。双轴单位分别标注。"

    def fig3(self):
        gt=self.ground()
        labels=self.labels()
        samples=self.obs()
        event_path=self.ref(RESULT/"interactions"/(TRIAL+"_events.json"),"independent contact event audit")
        events=json.loads(event_path.read_text(encoding="utf-8"))["events"]
        label_counts=Counter(x["state_label"] for x in labels)
        fig,axs=plt.subplots(2,2,figsize=(12.5,8),gridspec_kw={"height_ratios":[1.15,1]})
        names=list(LABELS)
        axs[0,0].barh(range(len(names)),[label_counts[x] for x in names],color="#35809a",alpha=.9)
        axs[0,0].set(yticks=range(len(names)),yticklabels=[LABELS[x] for x in names],xlabel="物理步数")
        axs[0,0].bar_label(axs[0,0].containers[0],padding=3,fontsize=8)
        axs[0,0].set_xlim(0,1.13*max(label_counts.values()))
        axs[0,0].invert_yaxis()
        axs[0,0].grid(axis="x",alpha=.2)
        recording=[]
        for side,label in (("left","左首次"),("right","右首次"),("both","双侧首次")):
            key = "bilateral_first_contact" if side=="both" else side+"_first_contact"
            gt_first=events[key]["timestamp_sim"]
            test_sides = ("left", "right") if side == "both" else (side,)
            sample_first=first_time(samples,lambda row: all(
                (slot(row,"tactile_observation")["virtual_tactile_"+s] or 0)>0 for s in test_sides))
            lag=(sample_first-gt_first)*1000 if sample_first is not None and gt_first is not None else None
            recording.append((label,from_time(gt_first),from_time(sample_first),"—" if lag is None else f"{lag:.1f} ms"))
        hold=first_time(labels,lambda r:r["state_label"]=="bilateral_hold_component")
        recording.append(("保持门槛",from_time(hold),"—","—"))
        self.table(axs[0,1],["事件","物理时间","响应首次采样","差值"],recording)
        for ax,side,label in zip(axs[1],("left","right"),("左侧","右侧")):
            ax.step(series(gt,"timestamp_sim"),series(gt,side+"_contact_gt"),
                    where="post",label="接触布尔真值",color=COLORS["truth"])
            ax.step(series(samples,"timestamp_sim"),response(samples,side),where="post",linestyle="--",
                    color=COLORS[side],label="抽象响应")
            first=first_time(gt,lambda r:bool(r[side+"_contact_gt"]))
            if first is not None:
                ax.set_xlim(first-.045,first+.09)
                ax.axvline(first,color=COLORS["truth"],lw=.75,ls=":")
            ax.set_title(label+"首次接触局部时间窗")
            ax.legend(frameon=False,loc="center right")
            self.style(ax,"真值标志 / 无量纲响应")
        return fig,"无接触、单侧及双侧事件","计数来自同一物理试次。仅右接触不在该抓取轨迹中出现。事件表采用实际保存数据。"

    def fig4(self):
        rows=[r for r in self.obs("camera_aligned") if r["regular_sample"]]
        gt=self.ground()
        t=series(rows,"timestamp_sim")
        vision=[slot(r,"visual_observation") for r in rows]
        detected=np.array([s.get("yolo_detection_status",s.get("detection_status"))=="detected" for s in vision])
        prior_rgb=np.array([s["rgbd_available"] for s in vision])
        fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True,gridspec_kw={"height_ratios":[.9,1,1]})
        states=[prior_rgb,detected,available(rows)]
        for i,(row, color) in enumerate(zip(states, (COLORS["visual"], "#293e54", COLORS["left"]))):
            axs[0].scatter(t[row],np.full(row.sum(),i),s=5,color=color)
            axs[0].scatter(t[~row],np.full((~row).sum(),i),s=5,color="#c5cbd1")
        axs[0].set(yticks=[0,1,2],yticklabels=["RGB-D 路径可用","YOLO 当帧检出","触觉代理可用"],ylim=(-.45,2.45))
        self.draw_responses(axs[1],rows)
        axs[1].legend(frameon=False,ncol=2,loc="upper left")
        axs[2].plot(t,1000*quality(rows,"sample_age"),color=COLORS["left"],lw=.85,label="抽象触觉样本年龄")
        axs[2].legend(frameon=False)
        self.style(axs[2],"年龄 / ms")
        for ax in axs:
            self.stage_marks(ax,gt)
        return fig,"视觉持续未检出时的抽象触觉观测","仅使用原有常规相机帧。灰点表示该行不可用或未检出。RGB-D 来源可读，YOLO 检测输出持续缺失。"

    def fig5(self):
        gt=self.ground()
        fig,axs=plt.subplots(2,1,figsize=(12,7),sharex=True)
        availability=[]
        for cond,tag in COND.items():
            rows=[r for r in self.obs("camera_aligned",cond) if r["regular_sample"]]
            attempts=self.obs("tactile_attempts",cond)
            color=COLORS[cond]
            t=series(rows,"timestamp_sim")
            axs[0].step(t,response(rows,"left"),where="post",ls="-" if cond=="nominal" else "--",
                       lw=1.0,color=color,label=tag)
            axs[1].plot(t,1000*quality(rows,"sample_age"),".-",ms=3.6,lw=.75,color=color,label=tag)
            # Explicitly mark expired/no delivered observation at fixed chart coordinate.
            invalid=~available(rows)
            axs[1].scatter(t[invalid],np.full(invalid.sum(),-3),marker="x",s=20,color=color)
            dropped=sum(r["attempt_status"]=="dropped_assumed" for r in attempts)
            availability.append(f"{tag} {invalid.sum()}/{len(rows)} 缺失帧，{dropped} 预设丢样")
        axs[0].set_ylim(-.03,1.03)
        axs[0].legend(frameon=False,ncol=3,loc="upper left")
        limit_ms=1000*self.config["max_sample_age_s"]
        axs[1].axhline(limit_ms,color="#5b6876",ls=":",label=f"有效年龄上限 {limit_ms:g} ms")
        axs[1].legend(frameon=False,ncol=2,loc="upper left",fontsize=8)
        for ax,y in zip(axs,("左无量纲响应","样本年龄 / ms")):
            self.stage_marks(ax,gt)
            self.style(ax,y)
        axs[1].set_ylim(bottom=-5)
        self.only_contact(axs[1],gt,lower=.28,upper=.03)
        return fig,"固定延迟与成段丢样敏感性",(
            "以常规相机帧时刻选取最近已送达样本。叉号为未取得有效观测。仿真故障均为假设。\n"
            "全程统计（画面仅显示接触附近） · " + "；".join(availability))

    @staticmethod
    def table(ax,head,rows):
        ax.set_axis_off()
        table=ax.table(cellText=rows,colLabels=head,loc="center",cellLoc="center")
        table.auto_set_font_size(False)
        table.set_fontsize(8.8)
        table.scale(1,1.6)
        for (i,_),cell in table.get_celld().items():
            cell.set_edgecolor("#cbd9dc")
            cell.set_facecolor("#dce8ec" if i==0 else "white" if i%2==0 else "#f4f8fa")

    def fig6(self):
        self.ground()
        self.labels()
        self.obs("camera_aligned")
        fig,ax=plt.subplots(figsize=(13,6))
        ax.axis("off")
        nodes=[
            (.19,.69,"仿真物理真值","左右法向力 / N\n接触位置和隐藏物体位姿","#5b6876"),
            (.51,.69,"仿真假设传感器","当前及历史同侧法向力\n采样、延迟、丢样","#406897"),
            (.82,.69,"模型可用观测","左右无量纲标量与质量向量\nRGB-D 及机器人公共状态","#176f83"),
            (.19,.25,"研究标签","无接触、单侧、双侧\n仿真保持组件与未知滑移","#835e76"),
            (.82,.25,"监督和离线评价","以试次与物理步关联\n保持标签和观测独立","#835e76"),
        ]
        for x,y,title,body,color in nodes:
            ax.text(x,y,title+"\n\n"+body,ha="center",va="center",fontsize=11,color=color,
                    bbox={"boxstyle":"round,pad=.82","fc":"#f7fbfc","ec":color},transform=ax.transAxes)
        for start,end in [((.32,.69),(.385,.69)),((.635,.69),(.699,.69)),
                          ((.19,.57),(.19,.38)),((.305,.25),(.69,.25))]:
            ax.annotate("",xy=end,xytext=start,xycoords=ax.transAxes,textcoords=ax.transAxes,
                        arrowprops={"arrowstyle":"-|>","lw":1.1,"color":"#607783"})
        return fig,"仿真真值、抽象观测与研究标签","上方路径用于生成观测，底层路径用于监督或离线评价。三层通过保存的主键与时间戳关联。"

    def fig7(self):
        gt=self.ground()
        fig,axs=plt.subplots(2,2,figsize=(12.8,8))
        conditions=(("ref_low","#1a705c"),("nominal",COLORS["left"]),("ref_high","#85529c"))
        for pair,side,side_label in zip(axs,("left","right"),("左","右")):
            force={r["physics_step"]:r[side+"_contact_force_gt"] for r in gt}
            for cond,color in conditions:
                reference=self.config["conditions"][cond]["reference_force_N"]
                label=f"F_ref = {reference:g} N"
                samples=self.obs(cond=cond)
                y=response(samples,side)
                t=series(samples,"timestamp_sim")
                x=np.array([force[r["physics_step"]] for r in samples])
                pair[0].step(t,y,where="post",lw=1.5,color=color,label=label)
                pair[1].scatter(x,y,s=10,color=color,alpha=.5,label=label)
            self.only_contact(pair[0],gt)
            self.stage_marks(pair[0],gt)
            self.style(pair[0],side_label+"无量纲响应")
            self.style(pair[1],side_label+"无量纲响应",f"生成输入的仿真{side_label}侧法向力 / N")
            for ax in pair:
                ax.set_ylim(-.03,1.03)
        axs[0,0].legend(frameon=False,loc="upper left")
        return fig,"抽象响应对 F_ref 的敏感性","三组仅改变人为参考尺度。图中离散点来自保存的同一物理轨迹，横轴力为生成机理中的仿真真值。"

    def provenance(self, index):
        self.ref(Path(__file__).resolve(),"figure generator")
        self.ref("configs/abstract_tactile_v1.json","frozen analysis and response configuration")
        self.ref("scripts/build_observations.py","upstream observation generator")
        self.ref("scripts/extract_interaction_labels.py","upstream truth and label extractor")
        self.ref(self.prior/"datasets/SIM_E01/physics_truth"/TRIAL/"steps.jsonl",
                 "immutable SIM-E01 original dense physics source")
        physics=self.ref(self.prior/"models/SIM_E01/carton_nominal/physics_config.json",
                         "immutable SIM-E01 model and physics settings")
        model=json.loads(physics.read_text(encoding="utf-8"))["model"]
        self.ref(self.prior/model["model_path"],"immutable SIM-E01 model XML")
        if index in (4,5,6):
            self.ref(self.prior/"datasets/SIM_E01/annotations"/TRIAL/"multimodal_frames.jsonl",
                     "immutable SIM-E01 original RGB-D and robot frame source")

    def run(self):
        for i in range(1,8):
            self.used={}
            self.provenance(i)
            fig,title,note=getattr(self,f"fig{i}")()
            fig.suptitle(f"图 {i:02d}  {title}",y=.98,fontsize=15)
            source=f"数据源 SIM-E01-01 {TRIAL} 冻结记录及 SIM-E02-A 派生数据"
            caption="\n".join((source,SCOPE,note))
            fig.text(.5,.016,caption,ha="center",va="bottom",fontsize=8.2,color="#516574",wrap=True)
            fig.tight_layout(rect=(.025,.14,.975,.94),w_pad=2.0,h_pad=2.15)
            outputs=[]
            for ext in ("png","pdf"):
                folder=self.out/("thesis_"+ext)
                folder.mkdir(exist_ok=True)
                path=folder/(f"figure_{i:02d}.{ext}")
                metadata={"Software":"SIM-E02-A saved-data figures"} if ext=="png" else {
                    "Creator":"SIM-E02-A saved-data figures","CreationDate":T0,"ModDate":T0}
                fig.savefig(path,dpi=175,bbox_inches="tight",pad_inches=.18,metadata=metadata)
                outputs.append({"path":self.record_path(path),"sha256":sha(path)})
            plt.close(fig)
            self.entries.append({"figure_id":f"SIM-E02-A-F{i:02d}","trial_id":TRIAL,"title":title,"caption":caption,
                                 "output_count":2,"outputs":outputs,
                                 "sources":[{"path":name,"sha256":self.source_hashes[name],"roles":sorted(v)}
                           for name,v in sorted(self.used.items())]})
        with (self.out/"figure_index.json").open("x",encoding="utf-8") as stream:
            json.dump({"figures":self.entries,"count":len(self.entries),"output_count":2*len(self.entries),
                       "matplotlib_version":PLOT_VERSION,"deterministic_pdf_metadata_utc":T0.isoformat(),
                       "script":str(Path(__file__).resolve()),"no_mj_step":True},stream,ensure_ascii=False,indent=2)
            stream.write("\n")
        print(json.dumps({"figure_count":len(self.entries),"outputs":2*len(self.entries)}))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    out=(args.out or root/"figures/SIM_E02_A").resolve()
    out.mkdir(parents=True,exist_ok=True)
    if any((out/name).exists() for name in ("figure_index.json","thesis_png","thesis_pdf")):
        raise FileExistsError("Figure outputs already exist; use a separate --out directory.")
    if not FONT.is_file():
        raise FileNotFoundError(f"Install the Noto Sans CJK font to render the Chinese figure captions: {FONT}")
    with tempfile.TemporaryDirectory(prefix="sim-e02a-mpl-") as cache:
        os.environ["MPLCONFIGDIR"]=cache
        import matplotlib
        matplotlib.use("Agg")
        global plt, PLOT_VERSION
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
        PLOT_VERSION=matplotlib.__version__
        font_manager.fontManager.addfont(str(FONT))
        plt.rcParams["font.family"]=font_manager.FontProperties(fname=FONT).get_name()
        plt.rcParams.update({"axes.unicode_minus":False,"pdf.fonttype":42,"savefig.facecolor":"white"})
        Plot(root,out).run()


if __name__=="__main__":
    main()
