"""Rebuild figures from local evidence, with one numeric source and traceable parents per figure."""
import csv,hashlib,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
R=Path(__file__).resolve().parents[1];F=R/'figures'
font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font));plt.rcParams['font.family']=font_manager.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({'pdf.fonttype':42,'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False})
blue='#126775';amber='#aa641d';red='#a23f39';slate='#415969'
def sh(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def j(p):return json.loads((R/p).read_bytes())
def c(p):return list(csv.DictReader((R/p).open(encoding='utf-8-sig')))
manifest=[]
def emit(i,title,fig,desc,values,parents):
    num=F/'numerical_sources'/('F%02d.json'%i)
    num.write_text(json.dumps(dict(figure=i,title=title,values=values,upstream={p:sh(R/p) for p in parents}),indent=2,ensure_ascii=False))
    fig.suptitle(title,ha='left',x=.04,y=.985,fontsize=16,color='#173346',weight='bold')
    fig.text(.04,.02,desc,color=slate,fontsize=9)
    fig.tight_layout(rect=(.01,.075,.985,.895))
    paths=[num,Path(__file__).resolve()]
    for ext in ['png','pdf']:
        p=F/('thesis_'+ext)/('F%02d.%s'%(i,ext));fig.savefig(p,dpi=160,facecolor='white');paths.append(p)
    manifest.append({'figure':i,'title':title,'files':{p.relative_to(R).as_posix():sh(p) for p in paths}});plt.close(fig)
p='local_safe_domain/pair_interval_separators.csv'
pairs=sorted(c(p),key=lambda x:float(x['continuous_distance_lower_m']))
fig,axs=plt.subplots(1,2,figsize=(10,4))
label=[s['geom_i']+' / '+s['geom_j'] for s in pairs[:6]]
for ax in axs:ax.grid(axis='x',alpha=.13)
axs[0].barh(label,[float(s['continuous_distance_lower_m'])*1000 for s in pairs[:6]],color=blue);axs[0].invert_yaxis()
axs[0].set_xlabel('全域净距下界（mm）');axs[0].set_title('下界最小的六对')
x=[float(s['continuous_distance_lower_m'])*1000 for s in pairs]
axs[1].plot(range(1,86),x,color=blue);axs[1].set_xlabel('按保守下界排序的碰撞对');axs[1].set_ylabel('连续下界（mm）');axs[1].set_title('85 个应检配对')
emit(1,'原碰撞网格在联合八轴局部域内的连续净距',fig,'静态连续几何证明  ·  限制对为 base_link–Link8  ·  本轮无动态净距采样',pairs,[p,'local_safe_domain/geometry_proof.json'])
path='bench_trajectory/bench_path.csv'; pm='bench_trajectory/bench_path_manifest.json'
a=c(path);m=j(pm);t=np.array([float(row['time_s']) for row in a]);dr=(np.array([float(row['q1_rad']) for row in a])-m['q_reference'][0])*1e3
fig,(ax,ax2)=plt.subplots(2,1,figsize=(8.6,5.2),sharex=True)
ax.plot(t,dr,color=blue,lw=2)
for lbl,k in [('W1',m['reference_indices']['safe_waypoint_1']),('W2',m['reference_indices']['safe_waypoint_2'])]:
    ax.scatter(t[k],dr[k],color=amber,zorder=2);ax.annotate(lbl,(t[k],dr[k]),xytext=(8,0),textcoords='offset points')
ax.set_ylabel('J1 参考变化（mrad）');ax.grid(alpha=.18)
ax2.plot(t,[float(x['left_m'])*1e3 for x in a],color=blue,label='左指');ax2.plot(t,[float(x['right_m'])*1e3 for x in a],color=amber,label='右指')
ax2.set_xlabel('参考轨迹时间（s）');ax2.set_ylabel('滑轨参考（mm）');ax2.legend(ncol=2);ax2.grid(alpha=.18)
emit(2,'局部往返参考与固定双指开口',fig,'247 行冻结参考  ·  W1 与 W2 为规划路点  ·  实际执行行数为 0',a,[path,pm])
p='reachable_sets/stop_reachable_set_certificate.json';d='local_safe_domain/local_safe_domain.json'
ce=j(p);domain=j(d);ratio=(np.array(ce['ideal_coordinate_max_deviation'])/domain['half_width_design']).tolist()
fig,ax=plt.subplots(figsize=(8,3.8));lab=['J'+str(i) for i in range(1,7)]+['左指','右指']
ax.bar(lab,np.array(ratio)*100,color=blue);ax.axhline(100,color=red,ls='--',label='各轴局部域边界');ax.set_ylabel('最大偏移界 / 域半宽（%）');ax.set_ylim(0,113);ax.grid(axis='y',alpha=.16);ax.legend(fontsize=9,loc='lower left')
emit(3,'理想连续模型下的八轴停止可达界',fig,'各轴按本轴几何域半宽归一化  ·  原 MuJoCo 离散实现的可达界仍未证明',{'joint':lab,'ratio':ratio,'halfwidth':domain['half_width_design'],'conditional_upper':ce['ideal_coordinate_max_deviation']},[p,d])
p='reachable_sets/soft_storage_slice.csv';e='reachable_sets/native_error_budget_target.json'
rows=c(p);positive=sorted([x for x in rows if float(x['signed_residual_m'])>=0],key=lambda x:float(x['signed_residual_m']))
fig,ax=plt.subplots(figsize=(8.5,4.3))
xx=[float(x['signed_residual_m'])*1e3 for x in positive];yy=[float(x['position_storage_slice_J'])*1e3 for x in positive]
ax.plot(xx,yy,color=blue,label='固定构型下恢复力的数值积分');remain=j(e)['remaining_J']*1000
ax.axhline(remain,ls='--',color=red,label='理想能量证明的剩余预算');ax.axvline(2.5,color=amber,alpha=.55);ax.grid(alpha=.17)
ax.set_xlabel('双指等式残差（mm）');ax.set_ylabel('能量（mJ）');ax.legend(fontsize=9)
emit(4,'双指软约束储能切片与剩余能量预算',fig,'单一静态几何切片  ·  2.50 mm 处超过余量  ·  实际停止序列与残差均未采集',{'slice':positive,'remaining_mJ':remain},[p,e])
p='thesis_summary/历史静止参考八轴误差.csv';rows=c(p)
fig,axs=plt.subplots(1,2,figsize=(10,4))
for series,marker,cl in [('M3_INDEP_SETTLE','x',amber),('M3_REAPPEAR_SETTLE','o',blue),('OBSPOSE03_SETTLE','+',red)]:
    rr=[a for a in rows if a['series']==series]
    for ax,s in zip(axs,[rr[:6],rr[6:]]):
        scale=1000 if len(s)==6 else 1e6
        ax.plot([int(x['axis']) for x in s],[float(x['last_error'])*scale for x in s],ls='none',marker=marker,color=cl,label=series,markersize=8)
axs[0].set(xticks=range(1,7),xlabel='旋转关节编号',ylabel='末帧跟踪误差（mrad）')
axs[1].set(xticks=[7,8],xticklabels=['左指','右指'],ylabel='末帧跟踪误差（µm）');axs[1].legend(fontsize=8)
for ax in axs:ax.grid(alpha=.18)
emit(5,'三段历史静止参考的末帧八轴误差',fig,'每段 128 个封存步  ·  来源与初始化独立登记  ·  不作为新台架的误差上界',rows,[p,'thesis_summary/历史静止参考来源.json'])
(F/'figure_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
