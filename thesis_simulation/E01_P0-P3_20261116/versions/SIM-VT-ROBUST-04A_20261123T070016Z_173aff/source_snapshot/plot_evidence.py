"""Six publication figures assembled from the independent file and FCL receipts."""
import csv, hashlib, json, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Patch

R=Path(__file__).resolve().parents[1]
F=R/'figures'
def read(f):return json.loads((R/f).read_bytes())
def csvrows(f):
    with (R/f).open(encoding='utf-8-sig') as fp:return list(csv.DictReader(fp))
def h(p):return hashlib.sha256((R/p).read_bytes()).hexdigest()
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':font.get_name(),'font.size':10,'axes.titlelocation':'left','axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'pdf.fonttype':42,'savefig.facecolor':'white'})
teal='#176573'; light='#d3e5e4'; orange='#bb602e'; blue='#486b9e'; ink='#27323e'; grey='#8d9ba5'
items=[]
def title(ax,s):ax.set_title(s,fontweight='bold',pad=12)
def save(fig,key,values,src):
    num='figures/numerical_sources/'+key+'.json';png='figures/thesis_png/'+key+'.png';pdf='figures/thesis_pdf/'+key+'.pdf'
    (R/num).write_text(json.dumps(values,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    fig.savefig(R/png,dpi=180,bbox_inches='tight');fig.savefig(R/pdf,bbox_inches='tight');plt.close(fig)
    items.append({'figure':key,'script':'source_snapshot/plot_evidence.py','data':num,'input_files_sha256':{p:h(p) for p in src},'outputs_sha256':{p:h(p) for p in [png,pdf,num,'source_snapshot/plot_evidence.py']}})
names=['fresh','immediate','after_fk','after_forward','final_readonly']
stages=['新实例','完整导入','静态 FK','静态求解','重施 warmstart']
statefile='restored_state/state_vectors.npz'
with np.load(R/statefile) as data:
    basis=data['historical'].view('<u8')
    bitmap=np.array([data[k].view('<u8')==basis for k in names])
    times=[float(data[k][0]) for k in names]
    ctrls=data['immediate'][44:52].copy()
fig,ax=plt.subplots(figsize=(10,3.4))
ax.imshow(bitmap,aspect='auto',interpolation='nearest',cmap=ListedColormap([orange,light]),vmin=0,vmax=1,extent=[-.5,145.5,4.5,-.5])
ax.set_yticks(range(5));ax.set_yticklabels([s+'  '+str(int(n))+'/146' for s,n in zip(stages,bitmap.sum(axis=1))])
ax.set_xticks([0,15,30,43,51,65,100,138,145]);ax.set_xlabel('归档状态槽位索引（从 0 起）')
for x in [29.5,43.5,51.5]:ax.axvline(x,c=ink,lw=.6)
title(ax,'完整状态各阶段逐位读回')
ax.legend(handles=[Patch(facecolor=light,label='与归档逐位一致'),Patch(facecolor=orange,label='不同')],loc='upper center',bbox_to_anchor=(.5,-.29),frameon=False,ncol=2)
fig.tight_layout()
save(fig,'F01_state',{'stages':names,'matched':bitmap.sum(axis=1).tolist(),'bitwise_match_mask':bitmap.astype(int).tolist()},[statefile,'state_readback/13_groups.csv'])
fig,axs=plt.subplots(1,3,figsize=(10.8,3.55),gridspec_kw={'width_ratios':[2,1,2.1]})
for ax,x,y,labs,unit in [(axs[0],range(6),ctrls[:6],['J1','J2','J3','J4','J5','J6'],'历史位置参考 / rad'),(axs[1],range(2),1000*ctrls[6:],['左','右'],'历史位置参考 / mm')]:
    ax.bar(x,y,color=teal,width=.65);ax.axhline(0,c=ink,lw=.7);ax.set_xticks(list(x));ax.set_xticklabels(labs);ax.set_ylabel(unit)
title(axs[0],'六轴 CTRL');title(axs[1],'双指 CTRL')
axs[2].plot(range(5),np.asarray(times)*1000,'o-',color=blue,lw=1.6)
axs[2].set_xticks(range(5));axs[2].set_xticklabels(['新建','导入','FK','求解','重施'],rotation=25)
axs[2].set_ylim(-15,300);axs[2].set_ylabel('仿真时钟 / ms');title(axs[2],'载入历史时钟，积分 0 步')
fig.tight_layout()
save(fig,'F02_ctrl_time',{'stages':names,'simulation_time_s':times,'ctrl_reference_six_rad_two_m':ctrls.tolist(),'physics_steps':0},[statefile,'state_readback/CTRL.csv','results/zero_motion.json'])
keys=['source_actual','A_N','A_S','W_N','W_S','B_N','B_S'];base='source_fcl/isolated/'
files=[base+k+'_receipt.json' for k in keys]; seven=[read(f) for f in files]
fig,axs=plt.subplots(1,2,figsize=(10.8,3.8),gridspec_kw={'width_ratios':[1.75,1]})
x=np.arange(7)
for ax,field,c,label in [(axs[0],'minimum_world',teal,'机器人与环境'),(axs[1],'minimum_self',blue,'机器人自碰')]:
    vals=np.array([r[field]['m'] for r in seven])*1000
    ax.bar(x,vals,color=c,width=.6);ax.set_xticks(x);ax.set_xticklabels(['源 S','A/N','A/S','W/N','W/S','B/N','B/S'],rotation=40)
    ax.set_ylabel('最近净距 / mm');title(ax,label);ax.grid(axis='y',alpha=.15);ax.set_axisbelow(True)
    if ax==axs[0]:
        for a,y in enumerate(vals):ax.text(a,y+1,format(y,'.2f'),ha='center',fontsize=8)
        ax.set_ylim(0,1.16*max(vals))
fig.tight_layout()
save(fig,'F03_static_distances',[{'state':k,'world':r['minimum_world'],'self':r['minimum_self'],'unit':'m','q8_f64le_sha256':r['request']['q8_sha256_le']} for k,r in zip(keys,seven)],files)
fields=['Link7_carton','Link7_table','Link7_mount','Link8_carton','Link8_table','Link8_mount']
labels=['左指 · carton','左指 · 工作台','左指 · 安装板','右指 · carton','右指 · 工作台','右指 · 安装板']
fig,ax=plt.subplots(figsize=(9,4.0));y=np.arange(6);delta={}
for i,(tag,c,m) in enumerate([('A',teal,'o'),('W',orange,'^'),('B',blue,'s')]):
    n,s=seven[1+2*i:3+2*i]
    delta[tag]=[(s['named_distance_m'][k]-n['named_distance_m'][k])*1e6 for k in fields]
    ax.scatter(delta[tag],y+(i-1)*.16,color=c,marker=m,label=tag,s=37,zorder=3)
ax.set_yticks(y);ax.set_yticklabels(labels);ax.invert_yaxis();ax.set_xlabel('净距变化 S − N / µm');ax.axvline(0,c=ink,lw=.85);ax.grid(axis='x',alpha=.2);ax.legend(frameon=False,ncol=3);title(ax,'固定六轴的双指替换：三种姿态、六个几何对')
fig.tight_layout()
save(fig,'F04_NS',dict(named_pairs=fields,unit='um',S_minus_N=delta),files[1:])
pairfiles=[base+k+'_pairs.csv' for k in keys];pairtables=[csvrows(f) for f in pairfiles]
first=pairtables[0];links=list(dict.fromkeys([r['body_a'] for r in first]+[r['body_b'] for r in first if r['domain']=='self']))
world=list(dict.fromkeys(r['body_b'] for r in first if r['domain']=='world'))
cols=links+world;Z=np.full((len(links),len(cols)),np.nan)
for r in first:Z[links.index(r['body_a']),cols.index(r['body_b'])]=int(r['explicit_fcl_pair_distance_call'])
assert sum(np.isfinite(Z).flat)==75 and np.nansum(Z)==45
signature=lambda t:{(z['body_a'],z['body_b'],z['query_eligible'],z['explicit_fcl_pair_distance_call']) for z in t}
assert all(signature(t)==signature(first) for t in pairtables)
fig,ax=plt.subplots(figsize=(9.6,5.9));cmap=ListedColormap(['#ddd5c8',teal]);cmap.set_bad('white')
ax.imshow(Z,vmin=0,vmax=1,cmap=cmap,aspect='auto',interpolation='nearest')
ax.set_xticks(range(len(cols)));ax.set_xticklabels([{'observed_support':'安装板','diagnostic_target':'carton','carton_work_support':'工作台'}.get(c,c) for c in cols],rotation=45,ha='right');ax.set_yticks(range(len(links)));ax.set_yticklabels(links)
ax.axvline(len(links)-.5,color=ink,lw=1.1);title(ax,'每个八轴状态的 75 对碰撞几何覆盖（共 7 个状态）')
ax.legend(handles=[Patch(facecolor=teal,label='逐对 FCL 距离（45）'),Patch(facecolor='#ddd5c8',label='冻结 ACM 允许（30）'),Patch(facecolor='white',edgecolor='#bbb',label='自身或重复组合')],loc='upper center',bbox_to_anchor=(.5,-.28),frameon=False,ncol=3)
fig.tight_layout()
save(fig,'F05_pairs',dict(candidate_pairs=[{k:r[k] for k in ['body_a','body_b','domain','query_eligible','explicit_fcl_pair_distance_call']} for r in first],states=keys,explicit_distances_per_state=[sum(int(r['explicit_fcl_pair_distance_call']) for r in t) for t in pairtables]),pairfiles)
sf='finger_comparison/sensitivity_mesh_geometry.csv';srows=csvrows(sf); assert len(srows)==540
sc=['L+','L-','R+','R-','++','--','+-','-+']
names_sc=['L+','L−','R+','R−','++','−−','+−','−+']
env=[('carton','carton'),('table','工作台'),('mount','安装板')]
fig,axs=plt.subplots(2,3,figsize=(12,5.9),sharex=True,sharey=True); sranges=[]
for ri,link in enumerate(['Link7','Link8']):
    for ci,(o,lbl) in enumerate(env):
        ax=axs[ri,ci]
        for ix,case in enumerate(sc):
            used=[r for r in srows if r['scenario']==case and r['pair']==link+'_'+o];vals=[float(r['signed_change_um']) for r in used]; assert len(vals)==10
            lo,med,hi=np.min(vals),np.median(vals),np.max(vals)
            sranges.append(dict(scenario=case,pair=link+'_'+o,stations=len(vals),min_um=lo,median_um=med,max_um=hi))
            ax.plot([ix,ix],[lo,hi],color=teal,lw=2.0);ax.scatter([ix],[med],s=19,color=orange,zorder=4)
        ax.axhline(0,c=ink,lw=.65);ax.grid(axis='y',alpha=.15)
        ax.set_xticks(range(8));ax.set_xticklabels(names_sc,rotation=20)
        title(ax,('左指' if ri==0 else '右指')+' · '+lbl)
        if not ci:ax.set_ylabel('距离变化 / µm')
fig.suptitle('源偏移量级内的双指敏感度：10 个冻结构型',x=.07,ha='left',fontsize=14,fontweight='bold')
fig.text(.07,.002,'竖线表示十个构型的实测几何变化范围，圆点为中位数。L/R 指单指，双符号依次表示左右滑块的坐标偏移方向。',size=9)
fig.tight_layout(rect=[0,.045,1,.96])
save(fig,'F06_sensitivity',dict(reference='same station with nominal finger coordinates',unit='um',ranges=sranges,number_of_geometry_rows=540),[sf,'finger_comparison/sensitivity_axes.csv','finger_comparison/sensitivity_03a_archived_FCL_summary.csv'])
(F/'figure_manifest.json').write_text(json.dumps(items,ensure_ascii=False,indent=2)+'\n')
