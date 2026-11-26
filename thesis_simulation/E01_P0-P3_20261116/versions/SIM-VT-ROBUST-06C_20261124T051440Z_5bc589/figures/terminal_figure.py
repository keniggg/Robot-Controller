"""Plot exact-arithmetic checks on registered ellipsoid witness directions."""
import sys,os,tempfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"audit"))
from io06c import get,records,sha,dump
cache=tempfile.TemporaryDirectory(dir=root/"figures",prefix=".mpl-")
os.environ["MPLCONFIGDIR"]=cache.name
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt,font_manager as fm
import numpy as np
font=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
if font.exists():plt.rcParams["font.family"]=fm.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({"axes.unicode_minus":False,"pdf.fonttype":42,"axes.spines.top":False,"axes.spines.right":False,"font.size":10})
p="terminal_invariant/ellipsoid_witness_points.csv";c="terminal_invariant/ellipsoid_witness_result.json"
w=records(root/p);s=get(root/c);threshold=s["sufficient_residual"];radius=s["radius"]
rows=sorted(w,key=lambda a:float(a["remainder_Pnorm_lo"]));indices=np.arange(1,len(rows)+1)
ratios=[float(v["remainder_Pnorm_lo"])/threshold for v in rows];inside=[float(v["image_Pnorm_hi"])/radius for v in rows]
fig,axes=plt.subplots(2,1,sharex=True,figsize=(8.8,5.3))
for ax,ys in zip(axes,[ratios,inside]):
    ax.axhline(1.,ls="--",c="#a64336",lw=1);ax.scatter(indices,ys,c=["#ac4435" if r>1 else "#1d6e75" for r in ratios],s=24)
    ax.grid(axis="y",alpha=.14)
axes[0].set_yscale("log");axes[0].set_ylabel("余项下界 / 充分判据上界")
axes[1].set_ylabel("后继范数上界 / 椭球半径");axes[1].set_ylim(-.02,1.12)
axes[1].set_xlabel("26 个预登记输入，按余项下界排序")
fig.suptitle("双指共同位移使统一余项判据失效",x=.08,y=.98,ha="left",weight="bold",fontsize=15,color="#234355")
fig.text(.08,.024,"两个红点为双指共同位移的正、负方向。26 个后继均落入椭球；整个椭球的不变性仍待证明。",fontsize=9)
fig.tight_layout(rect=(.025,.08,.99,.92))
names=[]
for ext in ("png","pdf"):
    name=f"figures/thesis_{ext}/F05.{ext}"
    assert not (root/name).exists()
    fig.savefig(root/name,dpi=155,format=ext);names.append(name)
plt.close(fig)
num="figures/numerical_sources/F05.json";dump(num,dict(title="终端椭球的充分判据与实际后继",threshold=threshold,radius=radius,
 values=[dict(direction=v["direction"],remainder_lower_ratio=r,image_upper_ratio=i) for v,r,i in zip(rows,ratios,inside)],inputs={f:sha(root/f) for f in [p,c]}))
names.extend([num,"figures/terminal_figure.py"])
entry=dict(id="F05",title="终端椭球的充分判据与实际后继",files={n:sha(root/n) for n in names})
dump("figures/全部论文图.json",get(root/"figures/figure_manifest.json")+[entry])
print("F05 compiled from",len(rows),"exact checks")
