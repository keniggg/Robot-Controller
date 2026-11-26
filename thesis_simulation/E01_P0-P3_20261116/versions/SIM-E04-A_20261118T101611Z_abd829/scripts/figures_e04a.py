"""Generate reproducible research figures for the offline controller replay."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from itertools import groupby
import os
from pathlib import Path
import tempfile

import numpy as np

from study_e04a import D, E03, F, R, jsonl, load, need, save, sha

EST=("R0_quality","M0_prototype","M1_prototype")
CONDS=("nominal","delay30","drop_burst")
STATE=("no_contact","left_only_contact","right_only_contact","bilateral_contact")
ACTIONS=("ABSTAIN_UNSAFE","REQUEST_NEW_OBSERVATION","MANUAL_REVIEW_REQUIRED","STOP_CLOSING","HOLD_POSITION",
         "CONTINUE_APPROACH_ALLOWED","CLOSE_SLOW_ALLOWED")
STATE_CN=("无","左","右","双")
ACT_CN=("拒识","重观测","人工复核","停闭","保持","接近","慢闭")
COND_CN=("名义","延迟 30 ms","成段丢样")
FONT=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
EPOCH=datetime(2000,1,1,tzinfo=timezone.utc)
COLORS=("#207681","#a36537","#72538a")


def coded(s):
    return STATE.index(s) if s in STATE else -1


def action(s):
    return ACTIONS.index(s)


class Builder:
    def __init__(self,root,out,plt):
        self.root,self.out,self.plt=root,out,plt
        self.split=load(E03/"configs/split_manifest.json")
        self.test={t:f["fold_id"] for f in self.split["folds"] for t in f["test"]}
        self.group=self.split["trial_to_source_group"]
        self.protocol=load(root/"configs/control_decision_protocol.json")
        self.series={}
        self.hashes={}
        self.refs={}
        self.scopes=[]
        self.entries=[]
        self.numerical=out/"numerical_sources"
        self.numerical.mkdir(parents=True)

    def relative(self,p):
        return str(p.relative_to(self.root)) if self.root in p.parents else str(p)

    def ref(self,p,role):
        p=(self.root/p).resolve(strict=True)
        self.refs.setdefault(p,set()).add(role)
        if p not in self.hashes:
            self.hashes[p]=sha(p)
        return p

    def stream(self,t,c,lo=None,hi=None):
        f=self.test[t]
        path=D/"replay"/f/c/(t+".jsonl")
        p=self.ref(path,"生成完毕的历史回放动作建议")
        self.ref(E03/"predictions"/f/c/(t+".jsonl"),"已有检查点的封存估计")
        self.ref(E03/"datasets/derived/audit"/c/(t+".npz"),"源交付与决策双时钟")
        if p not in self.series:
            self.series[p]=jsonl(p)
        data=self.series[p]
        lo=data[0]["timestamp_sim"] if lo is None else lo
        hi=data[-1]["timestamp_sim"] if hi is None else hi
        selected=[r for r in data if lo-1e-8<=r["timestamp_sim"]<=hi+1e-8]
        need(selected,"Empty plot time range")
        self.scopes.append(dict(trial_id=t,source_group_id=self.group[t],fold_id=f,condition=c,
                         source_time_range_s=[selected[0]["timestamp_sim"],selected[-1]["timestamp_sim"]],
                         estimators=list(EST),replay_path=str(path)))
        return selected

    def physical(self,t):
        p=E03/"datasets/derived/audit"/(t+"_events.json")
        return load(self.ref(p,"离线物理事件，仅用于绘图和审计"))

    def events(self,t):
        d=self.physical(t)
        e=d["events"]
        if isinstance(e,dict):
            return {k:v[0]["time_s"] if isinstance(v,list) else v["time_s"] for k,v in e.items() if v}
        return {r["event"] if "event" in r else r["event_type"]:r["time_s"] for r in e}

    def mark(self,ax,events):
        for key,time in events.items():
            ax.axvline(time,color="#4e717a",ls=":",lw=1,alpha=.85)
            ax.annotate(key,(time,.94),xycoords=ax.get_xaxis_transform(),xytext=(4,0),
                        textcoords="offset points",va="top",fontsize=8,color="#42616b")

    def timeline(self,axes,t,c,lo,hi,marks):
        rows=self.stream(t,c,lo,hi)
        x=[r["timestamp_sim"] for r in rows]
        base=dict(trial=t,condition=c,t=x,physical_annotations=marks,estimate={},action={})
        axs=list(axes)
        for m,c0 in zip(EST,COLORS):
            s=[coded(r["methods"][m]["advisory"]["contact_state"]) for r in rows]
            a=[action(r["methods"][m]["advisory"]["proposed_action"]) for r in rows]
            base["estimate"][m]=s
            base["action"][m]=a
            j=EST.index(m)*.08
            axs[0].step(x,np.asarray(s)+j,where="post",label=m,color=c0,lw=1.25)
            axs[1].step(x,np.asarray(a)+j,where="post",label=m,color=c0,lw=1.25)
        axs[0].set_yticks([-1,*range(4)],["空",*STATE_CN])
        axs[0].set_ylim(-1.35,3.8)
        axs[1].set_yticks(range(5),ACT_CN[:5])
        axs[1].set_ylim(-.35,4.8)
        axs[1].set_xlabel("封存仿真时间 / s")
        for ax in axs:
            self.mark(ax,marks)
            ax.set_xlim(lo,hi)
            ax.grid(alpha=.19,lw=.65)
        axs[0].set_ylabel("有效接触估计")
        axs[1].set_ylabel("动作建议")
        axs[0].legend(loc="lower left",ncol=3,frameon=False,fontsize=8)
        return base

    def fig1(self):
        self.ref(R/"replay_manifest.json","当前版本的实际适用试次和估计器")
        self.scopes.append(dict(trial_id=None,source_group_id=None,condition="protocol_design",
                            estimators=list(EST),source_time_range_s=None,replay_path=str(R/"replay_manifest.json")))
        from matplotlib.patches import FancyBboxPatch
        fig,ax=self.plt.subplots(figsize=(11.2,4.5))
        ax.axis("off")
        text=[
            (.05,.72,"封存模型状态与质量","三种估计器，共用决策协议"),
            (.05,.37,"已交付公开观测","机器人状态、视觉状态、许可"),
            (.39,.54,"因果质量门与状态机","过期、模式、单侧、双侧、失接触"),
            (.73,.54,"带时间戳动作建议","停止、保持、重观测、拒识"),
            (.40,.12,"独立事后风险审计","封存物理事件和真实状态用于计数"),
        ]
        ax.set_xlim(0,1)
        ax.set_ylim(0,1)
        for x,y,title,line in text:
            rect=FancyBboxPatch((x,y),.23,.15,boxstyle="round,pad=0.015",fc="#e7f0f1",ec="#8ca5a8")
            ax.add_patch(rect)
            ax.text(x+.115,y+.105,title,ha="center",fontsize=11,color="#123d48")
            ax.text(x+.115,y+.044,line,ha="center",fontsize=8,color="#43555d")
        def arrow(x,y,a,b,style="-"):
            ax.annotate("",xy=(a,b),xytext=(x,y),arrowprops=dict(arrowstyle="-|>",ls=style,color="#64838c",lw=1.4))
        arrow(.29,.79,.39,.65); arrow(.29,.45,.39,.59); arrow(.63,.62,.73,.62); arrow(.78,.53,.63,.23,"--")
        return fig,"离线夹持决策接口","虚线只连接已保存建议与事后审计。接口不发出执行指令。",text

    def contact_order(self,t,title):
        e=self.events(t)
        lo,hi=e["first_contact"]-.32,e["second_side_contact"]+.38
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.5),sharex=True)
        b=self.timeline(axs,t,"nominal",lo,hi,{"首侧":e["first_contact"],"第二侧":e["second_side_contact"]})
        return fig,title,f"{t}。完整首侧到第二侧区间为 {hi-lo-.7:.3f} s。竖线来自独立物理记录。",b

    def fig2(self):
        return self.contact_order("left_01","左先接触与动作建议")

    def fig3(self):
        return self.contact_order("right_01","右先接触与动作建议")

    def fig4(self):
        t="view_contact_01"
        e=self.events(t)
        lo,hi=e["second_side_contact"]-.29,e["second_side_contact"]+.6
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.5),sharex=True)
        b=self.timeline(axs,t,"delay30",lo,hi,{"物理双侧":e["second_side_contact"]})
        return fig,"双侧接触后停止闭合建议","30 ms 延迟条件。动作字段只描述建议和门控，停止建议没有改变封存轨迹。",b

    def fig5(self):
        t="loss_left_01"
        e=self.events(t)
        lo,hi=e["contact_loss"]-.4,e["contact_recovery"]+.55
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.6),sharex=True)
        b=self.timeline(axs,t,"nominal",lo,hi,{"失去全部接触":e["contact_loss"],"重获接触":e["contact_recovery"]})
        return fig,"受控释放、失接触与重获","竖线为事后物理事件。失接触路径不发出自动松爪或重新闭合命令。",b

    def fig6(self):
        t="loss_right_01"
        e=self.events(t)
        lo,hi=e["contact_loss"]-.30,e["contact_recovery"]+.31
        fig,axs=self.plt.subplots(3,2,figsize=(11.3,7.2),sharex=True,squeeze=False)
        nums=[]
        for i,(c,label) in enumerate(zip(CONDS,COND_CN)):
            rows=self.stream(t,c,lo,hi)
            x=np.asarray([r["timestamp_sim"] for r in rows])
            method=[r["methods"]["R0_quality"]["advisory"] for r in rows]
            age=[r["observation_age_ms"] for r in method]
            q=np.asarray([r["tactile_observation_valid"] for r in method])
            axs[i,0].plot(x,[np.nan if a is None else a for a in age],color=COLORS[0],lw=1)
            axs[i,0].scatter(x[~q],np.full((~q).sum(),-4),marker="x",color="#b25039",s=14,label="触觉不可用")
            axs[i,0].axhline(40,color="#945074",ls=":",lw=1)
            axs[i,0].set_ylabel(label+"\n样本年龄 / ms")
            y=[action(r["proposed_action"]) for r in method]
            axs[i,1].step(x,y,where="post",color=COLORS[0],lw=1.25)
            axs[i,1].set_yticks(range(5),ACT_CN[:5],fontsize=7)
            axs[i,1].set_ylim(-.2,4.4)
            nums.append(dict(trial=t,condition=c,t=x.tolist(),age_ms=age,tactile_valid=q.tolist(),advisory=y))
        for a in axs.flat:
            a.grid(alpha=.2)
            a.set_xlim(lo,hi)
        for a in axs[-1]:
            a.set_xlabel("封存仿真时间 / s")
        return fig,"延迟、丢样与拒识路径","年龄超过 40 ms 不可授权运动。示例使用 R0_quality；其他估计器沿用同一门控。",nums

    def fig7(self):
        fig,axs=self.plt.subplots(1,3,figsize=(13,4.7),sharey=True)
        values=[]
        for ax,c,lab in zip(axs,CONDS,COND_CN):
            bins={m:Counter() for m in EST}
            for t in sorted(self.test):
                seq=self.stream(t,c)
                for r in seq:
                    for m in EST:
                        y=r["methods"][m]["advisory"]
                        bins[m][y["proposed_action"]]+=1
            bottom=np.zeros(len(EST))
            palette=("#b55946","#4c8291","#ad8860","#718db2","#5e977e","#80719c","#855955")
            for i,category in enumerate(ACTIONS):
                v=np.array([bins[m][category] for m in EST])
                ax.bar(range(len(EST)),v,bottom=bottom,color=palette[i],label=ACT_CN[i] if np.any(v) else None)
                bottom+=v
            ax.set_title(lab)
            ax.set_xticks(range(len(EST)),["R0","M0","M1"])
            ax.grid(axis="y",alpha=.16)
            values.append(dict(condition=c,action_counts={m:dict(x) for m,x in bins.items()}))
        axs[0].set_ylabel("100 Hz 决策数")
        handles={}
        for a in axs:
            for h,label in zip(*a.get_legend_handles_labels()):
                handles[label]=h
        fig.legend(handles.values(),handles.keys(),loc="upper center",bbox_to_anchor=(.5,.88),ncol=7,frameon=False,fontsize=9)
        return fig,"三种估计器驱动同一决策器","历史输入没有当时可验证的运动许可。接近与慢闭许可的正向路径由软件测试独立覆盖。",values

    def fig8(self):
        report=load(self.ref(R/"software_safety_tests.json","明确标注的人为软件边界测试"))
        rows=report.get("cases",report.get("tests",[]))
        if isinstance(rows,dict):
            rows=[dict(name=k,**v) if isinstance(v,dict) else dict(name=k,passed=bool(v)) for k,v in rows.items()]
        need(isinstance(rows,list) and bool(rows),"Missing software safety cases")
        names=[]
        flags=[]
        for index,r in enumerate(rows):
            names.append(r.get("name",r.get("case",r.get("case_id",str(index)))))
            flags.append(bool(r.get("pass",r.get("passed",r.get("status")=="PASS"))))
            sequence=r.get("sequence",[])
            times=[x["timestamp_sim"] for x in sequence if isinstance(x.get("timestamp_sim"),(int,float))]
            self.scopes.append(dict(trial_id=names[-1],source_group_id="software_safety_fixture",
                condition="software_safety_test",estimators=sorted({x["estimator_id"] for x in sequence if x.get("estimator_id")}),
                source_time_range_s=[min(times),max(times)] if times else None,
                replay_path=str(R/"software_safety_tests.json")))
        n=len(flags)
        fig,ax=self.plt.subplots(figsize=(10.5,max(4.6,2.6+n*.26)))
        ax.barh(np.arange(n),np.ones(n),color=["#568a73" if x else "#b35042" for x in flags])
        ax.set_yticks(np.arange(n),names,fontsize=8)
        ax.set_xticks([])
        ax.invert_yaxis()
        for i,v in enumerate(flags):
            ax.text(.95,i,"PASS" if v else "FAIL",va="center",ha="right",fontsize=8,color="white")
        return fig,"软件安全边界独立试验","所有输入为软件测试构造，未用于增加物理试次数。",dict(names=names,passed=flags)

    def build(self):
        for i in range(1,9):
            self.refs={}
            self.scopes=[]
            self.ref(Path(__file__).resolve(),"图表脚本")
            self.ref("configs/control_decision_protocol.json","冻结控制协议")
            self.ref("configs/posthoc_audit_protocol.json","冻结离线风险评价口径")
            self.ref("audit/design_freeze.json","冻结回执")
            fig,title,note,data=getattr(self,f"fig{i}")()
            fig.suptitle(title,y=.975,fontsize=15)
            fig.text(.5,.017,note,ha="center",fontsize=8.6,color="#455c65")
            fig.tight_layout(rect=(.02,.085,.98,.87 if i==7 else .94))
            values=self.numerical/(f"figure_{i:02d}.json")
            save(values,dict(figure=i,values=data))
            outputs=[]
            for ext in ("png","pdf"):
                folder=self.out/("thesis_"+ext)
                folder.mkdir(parents=True,exist_ok=True)
                path=folder/(f"figure_{i:02d}."+ext)
                need(not path.exists(),"Figure already exists")
                meta=dict(Software="SIM-E04-A") if ext=="png" else dict(Creator="SIM-E04-A",CreationDate=EPOCH,ModDate=EPOCH)
                fig.savefig(path,dpi=155,metadata=meta)
                outputs.append(dict(path=self.relative(path),sha256=sha(path)))
            self.plt.close(fig)
            self.entries.append(dict(figure_id=f"SIM-E04-A-F{i:02d}",title=title,caption=note,
                                scopes=self.scopes,sources=[dict(path=self.relative(p),sha256=self.hashes[p],roles=sorted(roles))
                                                            for p,roles in sorted(self.refs.items())],
                                numerical=dict(path=self.relative(values),sha256=sha(values)),outputs=outputs))
        save(self.out/"figure_index.json",dict(figure_count=len(self.entries),entries=self.entries))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    x=p.parse_args()
    r=x.root.resolve(strict=True)
    dst=(x.out or r/F).resolve()
    with tempfile.TemporaryDirectory(prefix="matplotlib-",dir=Path.cwd()) as cache:
        os.environ["MPLCONFIGDIR"]=cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
        font_manager.fontManager.addfont(str(FONT))
        plt.rcParams.update({"font.family":font_manager.FontProperties(fname=str(FONT)).get_name(),
                             "pdf.fonttype":42,"axes.unicode_minus":False})
        Builder(r,dst,plt).build()


if __name__=="__main__":
    main()
