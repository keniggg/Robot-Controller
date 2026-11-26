"""Create the publication figures from frozen output tables. No scene image or simulation."""
import csv,json,os,sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'audit'))
from sources import j,sha
F=ROOT/'figures'
ff=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if ff.is_file():
    try:font_manager.fontManager.addfont(str(ff))
    except AttributeError:pass
    plt.rcParams['font.family']=font_manager.FontProperties(fname=str(ff)).get_name()
plt.rcParams.update({'pdf.fonttype':42,'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False})
blue,orange,red,ink='#126477','#b36a27','#a43b43','#213e50'
def c(p):
    with (ROOT/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def writej(p,v):
    with p.open('x',encoding='utf-8') as f:json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False)
manifest=[]
def finish(n,fig,title,caption,obs,up):
    stem='F%02d'%n
    fig.suptitle(title,x=.04,ha='left',fontsize=16,color=ink,y=.98,weight='bold')
    fig.text(.045,.025,caption,fontsize=9,color=ink)
    fig.tight_layout(rect=(.017,.09,.985,.89))
    data=F/'numerical_sources'/(stem+'.json')
    writej(data,dict(title=title,caption=caption,values=obs,upstream_sha256={p:sha(ROOT/p) for p in up}))
    files=[data,Path(__file__).resolve()]
    for fmt in ('png','pdf'):
        p=F/('thesis_'+fmt)/(stem+'.'+fmt)
        if p.exists():raise FileExistsError(p)
        fig.savefig(p,format=fmt,dpi=155);files.append(p)
    plt.close(fig)
    manifest.append(dict(id=stem,title=title,sha256={str(p.relative_to(ROOT)):sha(p) for p in files}))

src='soft_constraint_energy/whole_domain_storage_bands.csv';rows=c(src)
x=np.array([float(r['abs_residual_mm']) for r in rows]);lo=np.array([float(r['lower_mJ']) for r in rows]);hi=np.array([float(r['upper_mJ']) for r in rows])
fig,axs=plt.subplots(1,2,figsize=(9,4))
for ax in axs:
    ax.grid(alpha=.16);ax.set_xlabel('双指等式残差绝对值（mm）')
    t=np.linspace(0,x[-1],321)
    a=lo[-1]/x[-1]**2;b=hi[-1]/x[-1]**2
    ax.fill_between(t,a*t*t,b*t*t,color=blue,alpha=.22)
    ax.plot(t,a*t*t,color=blue);ax.plot(t,b*t*t,color=blue);ax.set_ylabel('位置储能（mJ）')
axs[0].set_title('全部局部几何域');axs[1].set_title('小残差范围')
axs[1].set_xlim(0,3);axs[1].set_ylim(0,3.8)
axs[1].vlines(2.5,lo[list(x).index(2.5)],hi[list(x).index(2.5)],colors=orange,linewidth=4)
finish(1,fig,'双指有限阻抗的位置储能界','解析上下界覆盖整个冻结几何域；同一残差可以对应不同储能。',rows,[src,'soft_constraint_energy/whole_domain_storage.json'])
p='interval_transition/first_boundary_axes.csv';r=c(p)
fig,(ax,ax2)=plt.subplots(1,2,figsize=(9.4,4))
for a,part,labels,unit in [(ax,r[:6],['J1','J2','J3','J4','J5','J6'],'rad/s²'),(ax2,r[6:],['左滑轨','右滑轨'],'m/s²')]:
    pos=np.arange(len(part));a.bar(pos-.19,[float(z['constrained_forward_qacc']) for z in part],.37,label='forward 瞬时加速度',color=orange)
    a.bar(pos+.19,[float(z['native_detached_LD_solve']) for z in part],.37,label='隐式速度更新的加速度',color=blue)
    a.set_xticks(pos);a.set_xticklabels(labels);a.set_ylabel(unit);a.axhline(0,color=ink,lw=.6);a.grid(axis='y',alpha=.16)
ax.legend(fontsize=8,loc='upper left');ax.set_title('六个转轴');ax2.set_title('两个滑轨')
finish(2,fig,'同一初态的瞬时加速度与首个隐式更新','由同一份零步原生反馈和分离的 LDL 线性求解得到。实际执行步数为 0。',r,[p,'interval_transition/first_boundary.json'])
p='discrete_energy_defect/first_native_energy.json';g=j(ROOT/p);wi='discrete_energy_defect/nonpassive_mathematical_witness.json';w=j(ROOT/wi)
pair=next(k for k in w.values() if isinstance(k,list) and k and isinstance(k[0],dict) and 'interval_total_defect_J' in k[0])[0]['interval_total_defect_J']
v=[g['total_defect_J'],pair];fig,ax=plt.subplots(figsize=(9.2,3.2))
for y,ds,col in zip([1,0],v,[blue,orange]):
    xx=np.array(ds)*1e6;ax.plot(xx,[y,y],lw=5,color=col,solid_capstyle='round');ax.scatter(xx,[y,y],color=col,s=30)
    ax.text(xx[0],y+.14,'%.4f'%xx[0] if abs(xx[1]-xx[0])<.01 else '%.2f 至 %.2f'%(xx[0],xx[1]),fontsize=10,color=ink)
ax.set_yticks([0,1]);ax.set_yticklabels(['盒内数学反例\n精确等式消元','已绑定初态\n首个原生边界']);ax.set_ylim(-.47,1.50);ax.set_xlim(-44,154);ax.axvline(0,color=ink,ls='--',lw=1);ax.grid(axis='x',alpha=.16);ax.set_xlabel('单个参考不变区间的能量变化（µJ）')
finish(3,fig,'同一局部域内的单步能量变化','上行适用于共同首个 2 ms 边界。下行的构型与速度没有从该初态可达的证明。',dict(first_edge_J=v[0],mathematical_witness_J=v[1]),[p,wi])
p='thesis_summary/历史接触共观测.csv';v=c(p);fig,(ax,ax2)=plt.subplots(1,2,figsize=(9,3.9))
lab=['ONLINE','INDEP','REAPPEAR'];pos=np.arange(3)
ax.bar(pos,[int(r['contact_exposures']) for r in v],color='#d8dfe2',label='采到的接触曝光');ax.bar(pos,[int(r['qualified_contact_exposures']) for r in v],color=blue,width=.36,label='合格接触曝光');ax.legend(fontsize=8,loc='lower left');ax.set_ylabel('原始曝光数');ax.set_ylim(0,15)
val=[float(r['duration_s']) for r in v];ax2.bar(pos,val,color=[blue,blue,orange]);ax2.set_ylim(0,1);ax2.set_ylabel('连续共观测（s）')
for i,y in enumerate(val):ax2.text(i,y+.03,'%.3f'%y,ha='center')
for a in (ax,ax2):a.set_xticks(pos);a.set_xticklabels(lab);a.grid(axis='y',alpha=.16)
finish(4,fig,'三条封存物理序列的接触共观测','每组 1 条物理序列，同一 carton 代理。06B 新增物理源组为 0。',v,[p,'thesis_summary/context.json'])
writej(F/'figure_manifest.json',manifest)
print('Created',len(manifest),'figure sets.')
