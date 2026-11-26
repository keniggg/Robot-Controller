"""Build figures using study tables only. No simulator, camera, or rendering dependency."""
import os,csv,json,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
cache=tempfile.TemporaryDirectory(dir=ROOT/"figures",prefix=".mpl-")
os.environ["MPLCONFIGDIR"]=cache.name
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt,font_manager as fm
import numpy as np
sys.path.insert(0,str(ROOT/"audit"))
from io06c import get,sha,records,dump
font=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
if font.is_file(): plt.rcParams["font.family"]=fm.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,"axes.unicode_minus":False,"pdf.fonttype":42,"font.size":10})
ink,teal,red,gold="#234355","#196e78","#a64539","#946721"
manifest=[]
def finish(stem,fig,title,note,data,paths):
    fig.suptitle(title,x=.06,y=.97,ha="left",weight="bold",fontsize=15,color=ink)
    fig.text(.06,.025,note,ha="left",color=ink,fontsize=9)
    fig.tight_layout(rect=(.025,.11,.98,.89))
    inputs={p:sha(ROOT/p) for p in paths}
    numeric=f"figures/numerical_sources/{stem}.json"
    dump(numeric,dict(title=title,note=note,values=data,inputs=inputs))
    names=["figures/plot.py",numeric]
    for ext in ["png","pdf"]:
        name=f"figures/thesis_{ext}/{stem}.{ext}"
        assert not (ROOT/name).exists()
        fig.savefig(ROOT/name,dpi=150,format=ext)
        names.append(name)
    plt.close(fig)
    manifest.append(dict(id=stem,title=title,files={name:sha(ROOT/name) for name in names}))
eq="equilibrium/three_equilibria.json";bp="equilibrium/bound_candidate.json"
geo="geometry_binding/local_safe_domain.json";gc="geometry_binding/pair_interval_separators.csv"
e=get(ROOT/eq);c=get(ROOT/bp);g=get(ROOT/geo)
old=e["A_original_reference"];index=[1,2]
oldoff=1000*(np.array(old["q8"])-np.array(old["reference_q8"]))[index]
delta=1000*(np.array(c["reference_q8"])-np.array(old["reference_q8"]))[index]
fig,ax=plt.subplots(1,2,figsize=(9.4,4))
x=np.arange(2);ax[0].bar(x-.2,oldoff,.38,label="旧参考下的静态偏移",color=red);ax[0].bar(x+.2,delta,.38,label="新设计的参考补偿",color=teal)
ax[0].axhline(0,color=ink,lw=.7);ax[0].set_xticks(x);ax[0].set_xticklabels(["J2","J3"]);ax[0].set_ylabel("相对原几何中心 / mrad");ax[0].legend(fontsize=8);ax[0].set_ylim(-9,11)
pairs=sorted(records(ROOT/gc),key=lambda r:float(r["continuous_distance_lower_m"]))[:5][::-1]
labels=[r["geom_i"]+" / "+r["geom_j"] for r in pairs]
vals=[1000*float(r["continuous_distance_lower_m"]) for r in pairs]
ax[1].barh(labels,vals,color=[teal]*4+[red],height=.58);ax[1].set_xlabel("全域连续净距下界 / mm");ax[1].tick_params(axis="y",labelsize=8)
finish("F01",fig,"静态参考补偿与局部碰撞几何","右图列出 85 对中下界最小的五对。所有数值来自新锚点的静态核验。",dict(old_offset_mrad=oldoff.tolist(),new_reference_change_mrad=delta.tolist(),pairs=labels,clearance_mm=vals),[eq,bp,geo,gc])
win="interval_transition/finite_freeze_windows.csv";f="interval_transition/finite_coverage.json"
rows=records(ROOT/win);idx=[int(r["last_reference_index"]) for r in rows];arm=1000*np.array([float(r["min_axis_room_rad"]) for r in rows]);jaw=1000*np.array([float(r["min_slider_room_m"]) for r in rows])
fig,ax=plt.subplots(2,1,sharex=True,figsize=(9,5))
for axis,values,label,color in zip(ax,[arm,jaw],["距转轴位置域边界 / mrad","距滑轨位置域边界 / mm"],[teal,red]):
    axis.plot(idx,values,c=color);axis.set_ylabel(label);axis.grid(axis="y",alpha=.18);axis.ticklabel_format(axis="y",style="plain",useOffset=False)
ax[1].set_xlabel("最后接受的参考行");ax[0].set_title("每条冻结分支从其参考边界起核算 246 个离散区间",loc="left",fontsize=10)
finish("F02",fig,"所有冻结位置在有限窗口内的最小关节余量","八轴位置域包含关系按最不利轴分别统计。正余量的时间范围限于所示窗口。",dict(last_row=idx,hinge_room_mrad=arm.tolist(),slider_room_mm=jaw.tolist()),[win,f,geo])
arm=np.array([float(r["last_max_hinge_speed_rad_s"]) for r in rows])*1e6
jaw=np.array([float(r["last_max_slider_speed_m_s"]) for r in rows])*1e9
fig,ax=plt.subplots(2,1,sharex=True,figsize=(9,4.9))
for axis,values,label,col in zip(ax,[arm,jaw],["转轴最大绝对速度 / µrad/s","滑轨最大绝对速度 / nm/s"],[teal,red]):
    axis.plot(idx,values,color=col);axis.set_ylabel(label);axis.grid(axis="y",alpha=.18)
ax[1].set_xlabel("最后接受的参考行")
finish("F03",fig,"参考冻结后 0.492 s 的八轴速度","各点为该参考行数学状态图的窗口末端。实际停稳速度、驻留时间和保持标准尚待绑定。",dict(last_row=idx,hinge_microrad_s=arm.tolist(),slider_nm_s=jaw.tolist()),[win,f])
co="thesis_summary/联合观测分母.csv";oldrows=records(ROOT/co);names=[r["version"] for r in oldrows]
good=[int(r["usable_contact"]) for r in oldrows];n=[int(r["contact_exposures"]) for r in oldrows];dur=[float(r["longest_sim_s"]) for r in oldrows]
fig,ax=plt.subplots(1,2,figsize=(9,3.9))
for axis,values,ylabel in zip(ax,[good,dur],["合格接触曝光数 / 帧","最长连续共观测 / s"]):
    axis.bar(names,values,color=[teal,teal,red],width=.55);axis.set_ylabel(ylabel);axis.set_ylim(0,max(values)*1.30);axis.grid(axis="y",alpha=.13)
    for j,val in enumerate(values):
        label=f"{val}/{n[j]}" if axis is ax[0] else f"{val:.3f} s"
        axis.text(j,val+max(values)*.035,label,ha="center")
finish("F04",fig,"第一阶段三个物理来源的接触期共观测","每组 13 个接触曝光，同一 carton 代理。REAPPEAR 的重新入画已成功，后续接触期合格共观测为零。",oldrows,[co])
dump("figures/figure_manifest.json",manifest)
print(len(manifest),"figures, each PNG/PDF + numerical source")
