"""Generate frozen-source contact prototype figures and numeric provenance."""
import argparse
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import tempfile

import numpy as np

from study import E02B, load, require, save, sha

METHODS=("R0_instant","R0_quality","M0_prototype","M1_prototype","robot_diagnostic")
CONDS=("nominal","delay30","drop_burst")
SHORT=("无","左","右","双")
NAMES=("无接触","仅左","仅右","双侧")
COND_CN={"nominal":"名义","delay30":"30 ms 延迟","drop_burst":"成段丢样"}
COLORS=("#2e7892","#248471","#96713a","#995685","#777985")
EPOCH=datetime(2000,1,1,tzinfo=timezone.utc)
FONT=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
D=Path("datasets/derived")


def records(p):
    with p.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def window_mask(x,a,b):
    return (x>=a-1e-9)&(x<=b+1e-9)


def box_scale(ax):
    ax.set_yticks([-1,0,1,2,3],["拒识",*SHORT],fontsize=8)
    ax.set_ylim(-1.45,3.45)
    ax.grid(axis="x",alpha=.2,lw=.6)


def detected(pred):
    return int(pred["contact_state_id"]) if pred["decision_valid"] else -1


class Study:
    def __init__(self,root,out,plt):
        self.root,self.out,self.plt=root,out,plt
        self.conf=load(root/"configs/split_manifest.json")
        self.test_fold={trial:f["fold_id"] for f in self.conf["folds"] for trial in f["test"]}
        self.stats=load(root/"results/evaluation_summary.json")
        self.figs=[]
        self.refs={}
        self.hashes={}
        self.scopes=[]
        self.preds={}
        self.truth_cache={}
        self.numeric=out/"numerical_sources"
        self.numeric.mkdir(parents=True)
        self.data=D

    def relative(self,p):
        return str(p.relative_to(self.root)) if self.root in p.parents else str(p)

    def ref(self,p,role):
        p=(self.root/p).resolve(strict=True)
        self.refs.setdefault(p,set()).add(role)
        if p not in self.hashes:
            self.hashes[p]=sha(p)
        return p

    def scoring_refs(self):
        self.ref("results/evaluation_summary.json","全组分类与事件统计")
        self.ref("results/prediction_manifest.json","模型、逐时刻预测和来源索引")
        self.ref("configs/split_manifest.json","冻结分组")
        self.scopes.extend(dict(fold_id=f,trial_id=t,condition=c,methods=list(METHODS))
                           for t,f in sorted(self.test_fold.items()) for c in CONDS)

    def audit_labels(self,t):
        if t not in self.truth_cache:
            p=E02B/"datasets/SIM_E02_B/research_labels"/(t+".jsonl")
            self.truth_cache[t]=records(p)
        self.ref(E02B/"datasets/SIM_E02_B/research_labels"/(t+".jsonl"),"独立稠密物理标签")
        return self.truth_cache[t]

    def series(self,t,c):
        f=self.test_fold[t]
        pred=self.ref(Path("predictions")/f/c/(t+".jsonl"),"冻结模型逐时刻预测")
        x=self.ref(D/"observations"/c/(t+".npz"),"100 Hz 白名单触觉")
        truth=self.ref(D/"labels"/(t+".npz"),"独立监督类别")
        obs_file=E02B/"datasets/SIM_E02_B/sensor_observation"/c/t/"tactile_samples.jsonl"
        self.ref(obs_file,"原触觉交付")
        self.ref(E02B/"datasets/SIM_E02_B/sensor_observation"/c/t/"tactile_attempts.jsonl","原计划采样与丢样")
        self.audit_labels(t)
        self.scopes.append(dict(fold_id=f,trial_id=t,condition=c,methods=list(METHODS)))
        if (t,c) not in self.preds:
            with np.load(x,allow_pickle=False) as file:
                v=file["X"]
            with np.load(truth,allow_pickle=False) as file:
                y=file["y"]
            pp=records(pred)
            xx=np.asarray([r["decision_time_s"] for r in pp])
            require(len(y)==len(pp)==len(v),"Time series interfaces are unequal")
            self.preds[(t,c)]=(xx,y,v,pp)
        return self.preds[(t,c)]

    def physical_bounds(self,t):
        rr=self.audit_labels(t)
        target=[r for r in rr if r["contact_state"]!="no_contact"]
        one=next(r["timestamp_sim"] for r in target)
        two=next(r["timestamp_sim"] for r in target if r["contact_state"]=="bilateral_contact")
        specials={e:r["timestamp_sim"] for r in rr for e in r["interaction_events"]}
        return one,two,specials

    def phase_trace(self,ax,t,c,low,high,events):
        time,y,v,rr=self.series(t,c)
        included=window_mask(time,low,high)
        selected=[r for i,r in enumerate(rr) if included[i]]
        xx=time[included]
        ys={"truth":y[included].tolist()}
        ax.step(xx,ys["truth"],where="post",color="#212c34",lw=2,alpha=.62,label="物理真值")
        for j,name in enumerate(("R0_quality","M0_prototype","M1_prototype")):
            row=[detected(r["methods"][name]) for r in selected]
            ys[name]=row
            ax.step(xx,np.asarray(row)+(.06+.06*j),where="post",lw=1.3,color=COLORS[j+1],label=name)
        for event,tim in events.items():
            ax.axvline(tim,color="#669092",alpha=.92,lw=.9,ls=":")
            ax.text(tim,3.22,event,va="bottom",ha="center",fontsize=8,color="#405d60")
        ax.set_xlim(low,high)
        box_scale(ax)
        ax.set_xlabel("冻结仿真时间 / s")
        return {"trial":t,"condition":c,"t_s":xx.tolist(),"series":ys,"physical_events":events}

    def figure1(self):
        self.ref("configs/split_manifest.json","分组与名义四类支持")
        d=[]
        for f in self.conf["folds"]:
            for role in ("train","validation","test"):
                group=f[role]
                self.scopes.extend(dict(fold_id=f["fold_id"],trial_id=t,condition="nominal",role=role) for t in group)
                support=np.zeros(4,dtype=int)
                for t in group:
                    p=self.ref(D/"labels"/(t+".npz"),"用于分组审计的独立监督支持")
                    with np.load(p,allow_pickle=False) as z:
                        support+=np.bincount(z["y"],minlength=4)
                d.append(dict(fold=f["fold_id"],role=role,trials=group,support=support.tolist()))
        fig,ax=self.plt.subplots(figsize=(10,5))
        z=np.array([r["support"] for r in d])
        ax.imshow(np.log10(z+1),aspect="auto",cmap="Blues")
        for i,row in enumerate(z):
            for j,n in enumerate(row):
                ax.text(j,i,int(n),va="center",ha="center",color="white" if n>300 else "#163652")
        ax.set_xticks(range(4),NAMES)
        ax.set_yticks(range(len(d)),[r["fold"]+" · "+r["role"]+" · "+str(len(r["trials"]))+" 源" for r in d])
        return fig,"整轨迹分组与四类支持量","计数采用名义 100 Hz 决策。相邻决策共享其物理试次。",d

    def figure2(self):
        self.scoring_refs()
        pooled=self.stats["pooled"]
        fig,axs=self.plt.subplots(len(CONDS),len(METHODS),figsize=(16,8.5))
        base={}
        for i,c in enumerate(CONDS):
            for j,m in enumerate(METHODS):
                p=next(row for row in pooled if row["condition"]==c and row["method"]==m)
                raw=np.asarray(p["gated"]["confusion"])
                require(raw.shape==(4,5),"Confusion must preserve reject output")
                val=np.divide(raw,raw.sum(axis=1)[:,None],out=np.zeros_like(raw,dtype=float),where=raw.sum(axis=1)[:,None]>0)
                ax=axs[i,j]
                ax.imshow(val,cmap="Blues",vmin=0,vmax=1)
                for y in range(4):
                    for x in range(5):
                        ax.text(x,y,raw[y,x],ha="center",va="center",color="white" if val[y,x]>.57 else "#203b4b",fontsize=7)
                ax.set_xticks(range(5),[*SHORT,"拒"],fontsize=8)
                ax.set_yticks(range(4),SHORT if j==0 else [],fontsize=8)
                if i==0:
                    ax.set_title(m,fontsize=9)
                if j==0:
                    ax.set_ylabel(COND_CN[c],fontsize=10)
                if i==len(CONDS)-1:
                    ax.set_xlabel("输出类别")
                base[c+"/"+m]=dict(confusion=raw.tolist(),macro_f1=p["gated"]["macro_f1"])
        return fig,"同一测试源组的门控混淆矩阵","格内按决策数计数，色深为每个真实类别内比例。最后一列为拒识。",base

    def figure3(self):
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.4))
        vals=[]
        for t,ax in zip(("left_01","right_01"),axs):
            a,b,_=self.physical_bounds(t)
            vals.append(self.phase_trace(ax,t,"nominal",a-.26,b+.32,{"首侧接触":a,"第二侧接触":b}))
            ax.set_title(t+f" · 完整单侧区间 {b-a:.3f} s",loc="left",fontsize=10)
        axs[0].legend(loc="lower left",ncol=4,fontsize=8,frameon=False)
        return fig,"仅左与仅右接触的完整预测时间线","窗口覆盖首侧到第二侧接触的全部中间过程。",vals

    def figure4(self):
        fig,axs=self.plt.subplots(2,1,figsize=(11,5.5))
        vals=[]
        for t,ax in zip(("loss_left_01","loss_right_01"),axs):
            _,_,physical=self.physical_bounds(t)
            a,b=physical["contact_loss"],physical["contact_recovery"]
            vals.append(self.phase_trace(ax,t,"nominal",a-.45,b+.5,{"完全丢失":a,"重获接触":b}))
            ax.set_title(t,loc="left",fontsize=10)
        axs[0].legend(loc="lower left",ncol=4,fontsize=8,frameon=False)
        return fig,"受控释放、接触丢失与重获","双侧是接触类别。释放和重获为物理事件，独立于滑移标签。",vals

    def figure5(self):
        fig,axs=self.plt.subplots(3,2,figsize=(12,7),sharex=True,squeeze=False)
        t="loss_left_01"
        _,_,physical=self.physical_bounds(t)
        origin=physical["contact_loss"]
        max_t=physical["contact_recovery"]+.35
        vals=[]
        for i,c in enumerate(CONDS):
            time,y,v,pred=self.series(t,c)
            keep=window_mask(time,origin-.23,max_t)
            xx=time[keep]
            vv=v[keep]
            yy=y[keep]
            q=vv[:,2].astype(bool)&vv[:,3].astype(bool)
            rows=[r for j,r in enumerate(pred) if keep[j]]
            raw=[r["methods"]["M1_prototype"]["raw_state"] for r in rows]
            gate=[detected(r["methods"]["M1_prototype"]) for r in rows]
            l,r=axs[i]
            l.plot(xx,np.where(vv[:,4].astype(bool)&~vv[:,5].astype(bool),np.nan,vv[:,6]*1000),
                   color=COLORS[0],label="采样年龄")
            l.axhline(40,color="#80637b",ls=":",label="40 ms 限制")
            l.scatter(xx[~q],np.zeros((~q).sum())-4,marker="x",color="#ab523c",s=14,label="输入不可用")
            l.set_ylabel(COND_CN[c]+"\n相对帧龄 / ms")
            l.set_ylim(-9,85)
            l.grid(alpha=.2)
            r.step(xx,yy,where="post",color="#28313c",alpha=.45,lw=2,label="物理真值")
            r.step(xx,[a if a is not None else -1 for a in raw],where="post",color="#b79653",ls="--",label="GRU 原始候选")
            r.step(xx,np.asarray(gate)+.11,where="post",color=COLORS[3],label="门控输出")
            box_scale(r)
            vals.append(dict(condition=c,t_s=xx.tolist(),truth=yy.tolist(),X=vv.tolist(),raw=raw,gated=gate))
        axs[0,0].legend(frameon=False,ncol=3,fontsize=7)
        axs[0,1].legend(frameon=False,ncol=3,fontsize=7)
        for ax in axs[-1]:
            ax.set_xlabel("冻结仿真时间 / s")
        return fig,"样本帧龄、门控和原始候选","窗内相同时刻来自同一物理试次。缺失触觉用显式掩码，叉号标记当前输入不可用。",vals

    def figure6(self):
        self.scoring_refs()
        self.ref("results/event_results.csv","逐事件物理和算法时钟")
        p=self.root/"results/event_results.csv"
        with p.open(encoding="utf-8",newline="") as f:
            src=list(csv.DictReader(f))
        event_names=("first_contact","second_side_contact","contact_loss","contact_recovery","contact_recovery_any_contact")
        safe=["首次","第二侧","丢失","重获侧别","任一侧重获"]
        event_col=next((k for k in ("event_type","event_name","event") if k in src[0]),None)
        latency_col=next((k for k in ("total_delay_s","physical_to_confirmation_s","total_confirmation_delay_s",
                                      "total_detection_delay_s","physical_to_model_delay_s") if k in src[0]),None)
        require(event_col is not None and latency_col is not None,"Event columns not mapped: "+str(list(src[0])))
        fig,axs=self.plt.subplots(1,3,figsize=(13,5.1),sharey=True)
        output=[]
        for c,ax in zip(CONDS,axs):
            subset=[row for row in src if row["condition"]==c]
            ax.set_title(COND_CN[c],fontsize=10)
            for j,m in enumerate(METHODS[:-1]):
                for i,e in enumerate(event_names):
                    group=[v for v in subset if v["method"]==m and v[event_col]==e]
                    x=[float(v[latency_col])*1000 for v in group if v[latency_col] not in ("","None","null")]
                    y=i+(j-1.5)*.17
                    ax.scatter(x,[y]*len(x),color=COLORS[j],alpha=.72,s=32,label=m if i==0 and c==CONDS[0] else None)
                    if len(x)<len(group):
                        ax.text(308,y,f"{len(group)-len(x)}",va="center",ha="center",fontsize=7,color=COLORS[j])
                    output.append(dict(condition=c,method=m,event=e,matched_ms=x,unmatched=len(group)-len(x),physical_events=len(group)))
            ax.grid(axis="x",alpha=.2)
            ax.set_yticks(range(len(event_names)),safe)
            ax.set_xlim(-8,317)
            ax.set_xlabel("物理事件至确认 / ms")
        axs[0].legend(loc="lower right",frameon=False,fontsize=7)
        return fig,"事件确认延迟与未确认数量","点为已确认事件，右侧数字为同系列未确认数量。确认需两条连续有效决策。",output

    def figure7(self):
        t="near_01"
        a,b,_=self.physical_bounds(t)
        tt,yy,vv,rr=self.series(t,"nominal")
        lo,hi=a-.035,b+.075
        dd=[r for r in self.audit_labels(t) if lo<=r["timestamp_sim"]<=hi]
        yy0=[{"no_contact":0,"left_only_contact":1,"right_only_contact":2,"bilateral_contact":3}[r["contact_state"]] for r in dd]
        fig,axs=self.plt.subplots(2,1,figsize=(9,5),sharex=True)
        xx=np.array([r["timestamp_sim"] for r in dd])
        axs[0].step((xx-a)*1000,yy0,where="post",color="#324a5a",lw=1.8,label="2 ms 物理状态")
        kk=window_mask(tt,lo,hi)
        tx=(tt[kk]-a)*1000
        axs[0].scatter(tx,yy[kk],color="#263945",label="100 Hz 真值",zorder=5)
        gate={}
        for index,(m,color) in enumerate((("R0_quality",COLORS[1]),("M1_prototype",COLORS[3]))):
            out=[detected(r["methods"][m]) for i,r in enumerate(rr) if kk[i]]
            gate[m]=out
            axs[0].scatter(tx,np.asarray(out)+(.1+.1*index),marker="x",color=color,label=m,zorder=6)
        box_scale(axs[0])
        axs[0].legend(loc="lower right",frameon=False,fontsize=8)
        for c,key in ((0,"左"),(1,"右")):
            axs[1].scatter(tx,vv[kk,c],label=key,color=COLORS[c],s=26)
        axs[1].set_xlabel("自首侧接触起计 / ms")
        axs[1].set_ylabel("抽象相对响应")
        axs[1].legend(frameon=False,fontsize=8)
        for ax in axs:
            ax.axvspan(0,(b-a)*1000,alpha=.12,color="#b26a31")
            ax.grid(axis="x",alpha=.23)
        values=dict(trial=t,physical_time_s=xx.tolist(),physical_label=yy0,decision_time_s=tt[kk].tolist(),X=vv[kk].tolist(),gated=gate)
        return fig,"8 ms 单侧过渡与 100 Hz 采样约束","两点确认与 10 ms 决策间隔限制极短状态确认。",values

    def write(self):
        for i in range(1,8):
            self.refs={}
            self.scopes=[]
            f_id=f"SIM-E03-A-F{i:02d}"
            self.ref(Path(__file__).resolve(),"图表代码")
            for source in ("configs/experiment_protocol.json","configs/training_protocol.json","configs/event_evaluation.json",
                           "audit/design_freeze.json"):
                self.ref(source,"冻结方法、特征与事件规则")
            figure,title,note,nums=getattr(self,f"figure{i}")()
            numeric=self.numeric/(f"figure_{i:02d}.json")
            save(numeric,dict(figure_id=f_id,title=title,values=nums))
            figure.suptitle(title,fontsize=15)
            figure.text(.5,.014,note+"\n数据源 SIM-E02-B 冻结仿真与 SIM-E03-A 留源输出。",ha="center",fontsize=8.5)
            figure.tight_layout(rect=(.018,.105,.98,.93))
            outputs=[]
            for ext in ("png","pdf"):
                dest=self.out/("thesis_"+ext)
                dest.mkdir(exist_ok=True,parents=True)
                p=dest/(f"figure_{i:02d}."+ext)
                require(not p.exists(),"Figure output already exists")
                meta={"Software":"SIM-E03-A frozen figures"} if ext=="png" else {
                    "Creator":"SIM-E03-A frozen figures","CreationDate":EPOCH,"ModDate":EPOCH}
                figure.savefig(p,dpi=150,metadata=meta)
                outputs.append(dict(path=self.relative(p.resolve()),sha256=sha(p)))
            self.plt.close(figure)
            self.figs.append(dict(figure_id=f_id,title=title,numeric={"path":self.relative(numeric.resolve()),"sha256":sha(numeric)},
                scopes=self.scopes,outputs=outputs,
                sources=[dict(path=self.relative(p),sha256=self.hashes[p],roles=sorted(roles)) for p,roles in sorted(self.refs.items())]))
        save(self.out/"figure_index.json",dict(entries=self.figs,figure_count=len(self.figs),pdf_and_png_outputs=2*len(self.figs)))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    x=p.parse_args()
    root=x.root.resolve(strict=True)
    out=(x.out or root/"figures").resolve()
    with tempfile.TemporaryDirectory(prefix="e03a-mpl-",dir=Path.cwd()) as config:
        os.environ["MPLCONFIGDIR"]=config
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
