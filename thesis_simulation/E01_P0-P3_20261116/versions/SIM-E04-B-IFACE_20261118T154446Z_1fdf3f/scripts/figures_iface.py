"""Make thesis figures from the actual bridge interface, software tests and archival replay."""
import argparse
import ast
import csv
from datetime import datetime, timezone
import os
from pathlib import Path
import tempfile

import numpy as np

from study_iface import E04, load, need, rows, save, sha

FONT=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
EPOCH=datetime(2000,1,1,tzinfo=timezone.utc)
EST=("R0_quality","M0_prototype","M1_prototype")
CORE_STOPS=("STOP","HOLD","REQUEST_NEW_OBSERVATION","REJECT","FAULT_LATCH")
PROPOSED=("ABSTAIN_UNSAFE","REQUEST_NEW_OBSERVATION","MANUAL_REVIEW_REQUIRED","STOP_CLOSING","HOLD_POSITION",
          "CONTINUE_APPROACH_ALLOWED","CLOSE_SLOW_ALLOWED")
COLORS=("#287985","#ac663d","#765390")
SOFTWARE=Path("results/software_tests.json")
REPLAY=Path("results/archived_replay/replay_summary.json")
ANALYSIS=Path("results/archived_replay")
STATIC=Path("results/mujoco_static_public_states.jsonl")


def deep(data,key):
    """Read a uniquely named field from the canonical bridge packet."""
    if isinstance(data,dict):
        if key in data:
            return data[key]
        for val in data.values():
            if isinstance(val,dict):
                out=deep(val,key)
                if out is not None:
                    return out
    return None


class Builder:
    def __init__(self,root,out,plt):
        self.root,self.out,self.plt=root,out,plt
        self.source={}
        self.scopes=[]
        self.entries=[]
        self.memory={}
        self.cache_hash={}
        self.out.joinpath("numerical_sources").mkdir(parents=True)

    def relative(self,p):
        return str(p.relative_to(self.root)) if self.root in p.parents else str(p)

    def ref(self,path,role):
        p=(self.root/path).resolve(strict=True)
        key=self.relative(p)
        self.source.setdefault(key,set()).add(role)
        if key not in self.cache_hash:
            self.cache_hash[key]=sha(p)
        return p

    def manifest(self):
        return load(self.ref(REPLAY,"存档回放模型、分组、转换和反馈统计"))

    def workspace_core(self):
        for p in sorted((self.root/"bridge").rglob("*.py")):
            self.ref(p,"实际桥接实现")

    def boxes(self,boxes,links,figsize=(11.4,4.6)):
        from matplotlib.patches import FancyBboxPatch
        fig,ax=self.plt.subplots(figsize=figsize)
        ax.set_xlim(0,1)
        ax.set_ylim(0,1)
        ax.axis("off")
        for b in boxes:
            x,y,w,h,head,txt=b
            ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=.014",fc="#eaf1f3",ec="#83a1a6",lw=1))
            ax.text(x+w/2,y+h*.68,head,ha="center",va="center",fontsize=11,color="#173e4a")
            ax.text(x+w/2,y+h*.28,txt,ha="center",va="center",fontsize=8.3,color="#425865")
        for x,y,a,b,style in links:
            ax.annotate("",xy=(a,b),xytext=(x,y),arrowprops=dict(arrowstyle="-|>",lw=1.25,
                       color="#547983",linestyle=style))
        return fig

    def fig1(self):
        self.workspace_core()
        self.manifest()
        boxes=[
            (.02,.55,.2,.22,"SIM-E03-A","R0／M0／M1 封存估计"),
            (.28,.55,.2,.22,"SIM-E04-A","原始动作建议和质量"),
            (.54,.55,.2,.22,"SIM-E04-B-IFACE","公开状态＋独立安全监督"),
            (.80,.55,.18,.22,"建议日志","无运动传输"),
            (.54,.11,.2,.22,"MuJoCo 静态读回","封存关节状态 → mj_forward"),
        ]
        links=[(.23,.66,.275,.66,"-"),(.49,.66,.535,.66,"-"),(.75,.66,.795,.66,"-"),(.64,.345,.64,.535,"-")]
        return self.boxes(boxes,links),"估计器到 MuJoCo 公开反馈桥接","结构图来自本版本实现。公开状态由静态计算读取，反向执行通路未开放。",dict(boxes=boxes,links=links)

    def fig2(self):
        self.workspace_core()
        boxes=[
            (.02,.63,.2,.2,"EstimatorAdapter","合法时刻、状态和质量"),
            (.28,.63,.2,.2,"DecisionAdapter","原建议和输出映射"),
            (.52,.40,.2,.28,"SafetySupervisor","模式、时钟、限位、许可\n故障锁存及复位"),
            (.78,.40,.2,.28,"CommandAdapter","STOP／HOLD／重观测\n拒绝和锁存，仅日志"),
            (.02,.12,.2,.2,"StateAdapter","关节、指间开口、末端"),
            (.28,.12,.2,.2,"MotionCertificate","绑定模型、状态与作用域"),
        ]
        links=[(.23,.73,.275,.73,"-"),(.49,.73,.515,.59,"-"),(.23,.22,.515,.45,"-"),
               (.49,.22,.515,.45,"-"),(.73,.55,.775,.55,"-")]
        return self.boxes(boxes,links),"状态、决策、监督与建议接口","证书生成保持 unavailable。输入异常时桥接给出拒绝或故障锁存。",dict(boxes=boxes,links=links)

    def fig3(self):
        self.workspace_core()
        self.ref(SOFTWARE,"反馈阶段和异常的软件合同测试")
        boxes=[
            (.02,.52,.19,.21,"命令创建","唯一命令 ID 和模型范围"),
            (.25,.52,.19,.21,"日志接收","记录因果接收时间"),
            (.48,.57,.21,.21,"影子接受","已记录合规建议或保护符号"),
            (.48,.17,.21,.21,"明确拒绝","门控拒绝或重复 ID"),
            (.76,.57,.22,.21,"物理执行阶段","执行器接受／执行／反馈为空"),
        ]
        links=[(.22,.625,.245,.625,"-"),(.45,.64,.475,.68,"-"),(.45,.58,.475,.28,"-"),(.70,.675,.755,.675,":")]
        return self.boxes(boxes,links),"命令建议和反馈状态机","影子接受与执行器接受分别建模。软件 Mock 回执具备独立来源标签。",dict(boxes=boxes,links=links)

    def tests(self):
        j=load(self.ref(SOFTWARE,"人工构造的软件边界测试"))
        r=j.get("cases",j.get("tests",j.get("results",[])))
        if isinstance(r,dict):
            r=[dict(name=k,**v) if isinstance(v,dict) else dict(name=k,pass_value=bool(v)) for k,v in r.items()]
        need(isinstance(r,list) and r,"Test receipt unavailable")
        return j,r

    def fig4(self):
        result,cases=self.tests()
        names=[str(c.get("name",c.get("test",c.get("case",c.get("id"))))) for c in cases]
        passed=[bool(c.get("passed",c.get("pass",c.get("pass_value",c.get("status")=="PASS")))) for c in cases]
        need(all(x!="None" for x in names),"Unnamed software fixture")
        fig,ax=self.plt.subplots(figsize=(11,max(5.8,len(names)*.31+2.4)))
        values=np.arange(len(names))
        ax.barh(values,np.ones(len(names)),color=["#5d8a77" if x else "#b65842" for x in passed],height=.73)
        ax.set_yticks(values,names,fontsize=8)
        ax.set_xticks([])
        ax.invert_yaxis()
        for i,b in enumerate(passed):
            ax.text(.96,i,"PASS" if b else "FAIL",ha="right",va="center",fontsize=9,color="white")
        self.scopes.append(dict(scope="software_fixture",source_file=str(SOFTWARE),trial_id=None,
                                source_group_id=None,range_s=None,estimator=None))
        return fig,"STOP、HOLD、拒绝和异常的独立软件测试","柱各代表一项软件合同测试。测试构造数据与物理试次分开保存。",dict(names=names,passed=passed)

    def certificates(self):
        matches=[]
        for p in sorted((self.root/"bridge").rglob("*.py")):
            tree=ast.parse(p.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node,ast.ClassDef) and node.name=="MotionCertificate":
                    self.ref(p,"实际证书字段定义")
                    fields=[]
                    for child in node.body:
                        if isinstance(child,ast.AnnAssign) and isinstance(child.target,ast.Name):
                            fields.append(child.target.id)
                    matches.extend(fields)
        need(matches,"MotionCertificate fields not found")
        return matches

    def fig5(self):
        fields=self.certificates()
        fig,ax=self.plt.subplots(figsize=(10.8,6.4))
        ax.axis("off")
        x0=[.08,.55]
        for i,key in enumerate(fields):
            y=.92-(i//2)*.103
            ax.text(x0[i%2],y,key,fontsize=10,va="center",color="#1e5762",
                    bbox=dict(boxstyle="round,pad=.32",fc="#e7f1f2",ec="#98afb2"))
        self.scopes.append(dict(scope="schema_only",source_file=None,trial_id=None,
                                source_group_id=None,range_s=None,estimator=None))
        return fig,"独立运动许可证书字段","字段直接读取证书数据结构。仅有软件构造的验证用例，真实运动许可未生成。",dict(fields=fields)

    def stream(self,t,condition,window=None):
        candidates=sorted((self.root/ANALYSIS/"streams").glob("*/"+condition+"/"+t+".jsonl"))
        need(len(candidates)==1,"Missing or ambiguous bridged stream")
        p=self.ref(candidates[0],"历史估计、原建议与影子命令并行记录")
        if p not in self.memory:
            self.memory[p]=rows(p)
        a=self.memory[p]
        span=window or (a[0]["timestamp_sim"],a[-1]["timestamp_sim"])
        selected=[r for r in a if span[0]-1e-8<=r["timestamp_sim"]<=span[1]+1e-8]
        need(selected,"Selected stream window is empty")
        f=selected[0]["fold_id"] if "fold_id" in selected[0] else p.parts[-3]
        archive=E04/"datasets/SIM_E04_A/replay"/f/condition/(t+".jsonl")
        self.ref(archive,"前序完整封存建议")
        self.ref(STATIC,"仿真公开状态静态读回")
        self.scopes.append(dict(scope="archived_replay",source_file=self.relative(p),trial_id=t,
                                source_group_id=selected[0]["source_group_id"],
                                range_s=[selected[0]["timestamp_sim"],selected[-1]["timestamp_sim"]],
                                estimator=" / ".join(EST),condition=condition,fold_id=f))
        return selected

    def physical_event(self,trial,event):
        p=self.ref(E04/"results/SIM_E04_A/event_decision_audit.csv","物理事件仅供独立图注")
        with p.open(encoding="utf-8",newline="") as f:
            return next(float(r["physical_event_time_s"]) for r in csv.DictReader(f)
                        if r["trial_id"]==trial and r["condition"]=="nominal" and
                        r["estimator_id"]=="R0_quality" and r["event"]==event)

    def fig6(self):
        t0=self.physical_event("left_01","second_side_contact")
        seq=self.stream("left_01","nominal",(t0-.018,t0+.085))
        pick=next((r for r in seq if r["methods"]["R0_quality"]["advisory"]["proposed_action"]=="STOP_CLOSING"),seq[0])
        bridge=pick["methods"]["R0_quality"]["bridge"]
        public=pick.get("state",pick.get("robot_state"))
        ts=pick["timestamp_sim"]
        stages=(
            ("state_timestamp","静态状态采样",public),
            ("command_created_time","命令创建",bridge),
            ("command_received_time","命令接收",bridge),
            ("shadow_acceptance_time","影子接受",bridge),
            ("command_accepted_time","物理命令接受",bridge),
            ("command_rejected_time","命令拒绝",bridge),
            ("command_executed_time","物理执行",bridge),
            ("execution_feedback_time","执行反馈",bridge),
        )
        points=[]
        for k,label,packet in stages:
            value=deep(packet,k)
            points.append(dict(key=k,label=label,time_s=value))
        fig,ax=self.plt.subplots(figsize=(10,4.7))
        for i,item in enumerate(points):
            v=item["time_s"]
            if isinstance(v,(float,int)) and np.isfinite(v):
                shown=1000*(v-ts)
                ax.scatter([shown],[i],color="#267987",s=52,zorder=4)
                ax.annotate(f"{shown:+.1f} ms",(shown,i),xytext=(8,0),textcoords="offset points",va="center",fontsize=9)
            else:
                ax.text(.06,i,"空",transform=ax.get_yaxis_transform(),va="center",color="#646e78")
        ax.set_yticks(range(len(points)),[r["label"] for r in points])
        ax.grid(axis="x",alpha=.2)
        ax.axvline(0,ls=":",lw=1,color="#54747d")
        ax.set_xlim(-90,35)
        ax.invert_yaxis()
        ax.set_xlabel(f"相对当前决策 {ts:.3f} s / ms")
        return fig,"静态采样、影子回执与物理反馈的时间字段","时间点取自真实历史回放显示路径。日志时钟及静态状态不产生实际执行回执。",dict(t_pick=ts,points=points)

    def bridge_intent(self,packet):
        got=[]
        for key in ("command_type","intent","action_type","status"):
            v=deep(packet,key)
            if v in CORE_STOPS:
                got.append(v)
        return got[0] if got else None

    def fig7(self):
        t="loss_right_01"
        origin=self.physical_event(t,"contact_loss")
        seq=self.stream(t,"nominal",(origin-.202,origin+.358))
        x=[r["timestamp_sim"] for r in seq]
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.8),sharex=True)
        ans={}
        for i,(m,color) in enumerate(zip(EST,COLORS)):
            old=[PROPOSED.index(r["methods"][m]["advisory"]["proposed_action"]) for r in seq]
            bridged=[self.bridge_intent(r["methods"][m]["bridge"]) for r in seq]
            need(any(z is not None for z in bridged),"Cannot identify bridge output command type")
            y=[CORE_STOPS.index(z) if z in CORE_STOPS else -1 for z in bridged]
            axs[0].step(x,np.array(old)+.065*i,where="post",label=m,color=color,lw=1.25)
            axs[1].step(x,np.array(y)+.065*i,where="post",label=m,color=color,lw=1.25)
            ans[m]=dict(old_advisory=old,bridge_log=bridged)
        axs[0].set_yticks(range(5),["拒识","重观测","复核","停闭","保持"],fontsize=8)
        axs[1].set_yticks([-1,*range(len(CORE_STOPS))],["空","停","保持","重观测","拒绝","锁存"],fontsize=8)
        for ax in axs:
            ax.axvline(origin,ls=":",color="#5e7b88",lw=1.2)
            ax.grid(alpha=.2)
        axs[0].set_ylabel("前序建议")
        axs[1].set_ylabel("桥接影子命令")
        axs[0].legend(frameon=False,ncol=3,fontsize=8,loc="upper left")
        axs[1].set_xlabel("封存仿真时间 / s")
        return fig,"失接触与接口故障锁存","竖线是独立物理事件。保留 M0 的原始判断和新停闭缺口，桥接日志无执行反馈。",dict(rows=t,time=x,physical_loss_s=origin,methods=ans)

    def build(self):
        for i in range(1,8):
            self.source={}
            self.scopes=[]
            self.ref(Path(__file__).resolve(),"绘图脚本")
            self.ref("configs/interface_protocol.json","冻结无运动模式与输入约束")
            self.ref("audit/design_freeze.json","冻结时刻与程序哈希")
            fig,title,caption,samples=getattr(self,f"fig{i}")()
            values=self.out/"numerical_sources"/f"figure_{i:02d}.json"
            save(values,dict(title=title,caption=caption,data=samples))
            fig.suptitle(title,fontsize=15)
            fig.text(.50,.017,caption,ha="center",fontsize=8.6,color="#465963")
            fig.tight_layout(rect=(.02,.09,.98,.94))
            outputs=[]
            for fmt in ("png","pdf"):
                folder=self.out/("thesis_"+fmt)
                folder.mkdir(parents=True,exist_ok=True)
                pic=folder/(f"figure_{i:02d}."+fmt)
                need(not pic.exists(),"Image already exists")
                metadata=dict(Software="SIM-E04-B-IFACE") if fmt=="png" else dict(
                    Creator="SIM-E04-B-IFACE",CreationDate=EPOCH,ModDate=EPOCH)
                fig.savefig(pic,dpi=150,metadata=metadata)
                outputs.append(dict(path=self.relative(pic),sha256=sha(pic)))
            self.plt.close(fig)
            figure=f"SIM-E04-B-IFACE-F{i:02d}"
            self.entries.append(dict(figure_id=figure,title=title,caption=caption,
                scopes=self.scopes,sources=[dict(path=p,sha256=self.cache_hash[p],roles=sorted(r))
                                            for p,r in sorted(self.source.items())],
                numerical=dict(path=self.relative(values),sha256=sha(values)),outputs=outputs))
        save(self.out/"figure_index.json",dict(figure_count=len(self.entries),entries=self.entries))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",required=True,type=Path)
    parser.add_argument("--out",type=Path)
    opt=parser.parse_args()
    r=opt.root.resolve(strict=True)
    out=(opt.out or r/"figures").resolve()
    with tempfile.TemporaryDirectory(prefix="mpl-",dir=Path.cwd()) as cache:
        os.environ["MPLCONFIGDIR"]=cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
        font_manager.fontManager.addfont(str(FONT))
        plt.rcParams.update({"font.family":font_manager.FontProperties(fname=str(FONT)).get_name(),
                             "pdf.fonttype":42,"axes.unicode_minus":False})
        Builder(r,out,plt).build()


if __name__=="__main__":
    main()
