"""Rebuild six figures from this sealed version (run in a writable reproduction copy)."""
import csv, hashlib, json, math, os, sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
R=Path(__file__).resolve().parents[1]
F=R/'figures'
font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font))
    plt.rcParams['font.family']=font_manager.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'pdf.fonttype':42})
blue='#18626f'; red='#a53c36'; amber='#a46718'; grey='#506372'
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def readcsv(p):return list(csv.DictReader((R/p).open(encoding='utf-8-sig')))
def readj(p):return json.loads((R/p).read_bytes())
def source(i,data,parents):
    path=F/'numerical_sources'/('F%d.json'%i)
    path.write_text(json.dumps(dict(data=data,parents={p:h(R/p) for p in parents}),ensure_ascii=False,indent=2))
    return path
ledger=[]
def save(i,title,fig,src,subtitle):
    fig.suptitle(title,x=.06,y=.98,ha='left',fontsize=16,weight='bold',color='#143544')
    fig.text(.06,.018,subtitle,color=grey,fontsize=8.2)
    fig.tight_layout(rect=(.025,.07,.987,.915))
    paths=[]
    for kind in ['png','pdf']:
        out=F/('thesis_'+kind)/('F%02d.%s'%(i,kind))
        fig.savefig(out,dpi=165,facecolor='white')
        paths.append(out)
    plt.close(fig)
    ledger.append(dict(figure=i,title=title,files={p.relative_to(R).as_posix():h(p) for p in paths+[src,Path(__file__).resolve()]}))
def label(ax,x,y,t,fill):
    ax.text(x,y,t,ha='center',va='center',transform=ax.transAxes,fontsize=11,
        bbox=dict(boxstyle='round,pad=.53',edgecolor=fill,facecolor='white',linewidth=1.6))
def arrow(ax,a,b):
    ax.annotate('',xy=b,xytext=a,xycoords='axes fraction',arrowprops=dict(arrowstyle='->',lw=1.7,color=grey))
events=[json.loads(s) for s in (R/'owner_audit/events.jsonl').read_text().splitlines()]
cases=readcsv('tests/owner_cases.csv')
titles={x['case_id']:x['scenario'] for x in cases}
normal=[e for e in events if e['case_id']=='normal_stop']
# Architecture nodes are bound to implemented types and real event fields.
nodes=[(.14,.75,'六轴轨迹缓存'),(.14,.27,'双指闭合曲线'),(.48,.51,'单一八路参考所有者\n索引、代次、停止锁存'),(.84,.75,'八路冻结参考\n软件日志'),(.84,.27,'状态反馈与测量\n轴序、身份、时钟')]
links=[((.24,.74),(.36,.56)),((.24,.28),(.36,.45)),((.60,.56),(.72,.74)),((.60,.45),(.72,.28))]
fig,ax=plt.subplots(figsize=(9.5,3.9));ax.axis('off')
for x,y,t in nodes:label(ax,x,y,t,blue)
for a,b in links:arrow(ax,a,b)
src=source(1,{'nodes':nodes,'links':links,'axis_order':['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger'],'observed_reference_owner':normal[-1]['reference_owner']},['source/stop_owner.py','source/stop_owner_adapter.py','source/measurement.py','owner_audit/events.jsonl'])
save(1,'八路位置参考由同一所有者冻结',fig,src,'研究台架软件  ·  本轮执行器派发为零')
states=['RUNNING','STOP_REQUESTED','STOP_LATCHED','REFERENCE_FROZEN','DECELERATING','ARM_SETTLED','FINGER_SETTLED','ALL_SETTLED','HOLDING','FAULT']
examples=['normal_stop','fingers_closing','arm_moving','hold_overwrite']
series=[]
for name in examples:
    seq=[e for e in events if e['case_id']==name]
    transitions=[]
    for e in seq:
        if not transitions or e['state']!=transitions[-1]['state']:
            transitions.append(dict(state=e['state'],event=e['event'],step=e['source_step'],event_index=e['event_index']))
    series.append(dict(case=name,name=titles[name],transitions=transitions))
fig,axs=plt.subplots(2,2,figsize=(11.2,6.8),sharey=True)
for ax,s in zip(axs.flat,series):
    seq=s['transitions']; y=[states.index(e['state']) for e in seq];x=[e['event_index'] for e in seq]
    ax.step(x,y,where='post',color=blue);ax.scatter(x,y,s=20,color=[red if n==9 else blue for n in y])
    ax.set_title(s['name'],loc='left',fontsize=11);ax.set_xlabel('同一用例内的事件序号')
    ax.set_yticks(range(len(states)));ax.set_yticklabels(states,fontsize=8);ax.grid(axis='y',alpha=.15)
src=source(2,series,['owner_audit/events.jsonl','tests/owner_cases.csv','source/stop_owner.py'])
save(2,'STOP/HOLD 状态机在四种软件用例中的转移',fig,src,'事件序号保留同一仿真步内的状态顺序  ·  任一轴组仍运动时，停稳资格不能成立')
fb=[e for e in normal if e['event']=='feedback']
fig,axs=plt.subplots(2,1,figsize=(9.5,5.4),sharex=True)
t=[e['sim_time_ns']/1e6 for e in fb]
freeze=next(e['sim_time_ns']/1e6 for e in normal if e['event']=='reference_freeze')
for i in range(8):
    a=axs[0 if i<6 else 1]
    v=[(e['q_reference8'][i]-fb[0]['q_reference8'][i])*1000 for e in fb]
    a.plot(t,v,marker='.',label='J'+str(i+1) if i<6 else ('左指' if i==6 else '右指'))
for ax,unit in zip(axs,['六轴参考变化（mrad）','滑轨参考变化（mm）']):
    ax.axvline(freeze,ls='--',color=red,label='八路冻结');ax.set_ylabel(unit);ax.grid(alpha=.18);ax.legend(ncol=4,fontsize=8,loc='upper right')
axs[-1].set_xlabel('软件用例模拟时间（ms）')
src=source(3,{'freeze_fixture_ms':freeze,'normal_stop_feedback':fb},['owner_audit/events.jsonl'])
save(3,'同一停止事件下的六轴与双指参考',fig,src,'参考变化相对首条记录  ·  锁存后保留最后合法参考  ·  时间轴来自软件测试输入')
# Exercise the same numerical fixture and measurement API as the unit test.
import runpy
m=runpy.run_path(str(R/'tests/measurement_cases.py'),run_name='measurement_fixture')
r=m['rec']()
for k in range(4):m['sample'](r,k,c=.02-.002*k)
m['events'](r)
met=r.summarize()['stops'][0]
g=met['freeze_to_settled_travel']
fig,axs=plt.subplots(1,2,figsize=(10.5,4.1))
axs[0].bar(['J1','J2','J3','J4','J5','J6'],np.array(g['arm_max_abs_rad'])*1000,color=blue);axs[0].set_ylabel('峰值关节位移（mrad）')
labels=['末端参考点','材料表面点','两指坐标差缩小','最小外障碍净距']
initial=r.samples[0];final=r.samples[2]
gap=lambda row:row['right_finger_actual']-row['left_finger_actual']
vals=[g['ee_max_from_start_m'],g['link8_surface_max_from_start_m'],gap(initial)-gap(final),g['minimum_clearance_m']]
axs[1].barh(labels,np.array(vals)*1000,color=[blue,blue,amber,grey]);axs[1].set_xlabel('长度（mm，对数坐标）');axs[1].set_xscale('log')
for ax in axs:ax.grid(alpha=.18)
src=source(4,{'evidence':'fabricated triangle and deterministic motion to test metric definitions','stopping_metrics':met,'labels':labels,'values_m':vals,'pad_gap_m':None},['tests/measurement_cases.py','source/measurement_geometry.py','source/measurement.py'])
save(4,'停止区间的角位移、表面位移和净距各自计量',fig,src,'数值来自确定性软件检验用例  ·  滑轨坐标差与夹垫净间隙分开登记  ·  台架物理制动距离待测')
rr=readj('geometry/range_receipt.json');samples=readcsv('geometry/static_interpolation.csv');bounds=readcsv('geometry/reachable_boundary.csv')
fig,axs=plt.subplots(1,2,figsize=(10.7,4.4));axs[0].barh([b['geom'] for b in bounds],[float(b['reach_upper_m']) for b in bounds],color=blue)
axs[0].axvline(rr['inner_face_abs_m'],color=red,ls='--',label='外围固定墙面');axs[0].legend(loc='lower right',fontsize=8);axs[0].set_xlabel('相对世界原点的长度上界（m）')
axs[1].plot([float(e['fraction']) for e in samples],[int(e['n_disallowed_contact_records']) for e in samples],color=red)
axs[1].set_xlabel('静态插值位置');axs[1].set_ylabel('未允许接触记录数（MuJoCo）');axs[1].grid(alpha=.2)
src=source(5,{'geometry':rr,'reach':bounds,'static_path':samples},['geometry/range_receipt.json','geometry/reachable_boundary.csv','geometry/static_interpolation.csv','geometry/static_fcl_pairs.csv'])
save(5,'外围边界与机器人内部碰撞分别核验',fig,src,'原机器人几何  ·  左图覆盖完整机械行程  ·  右图为离散静态构型  ·  未执行轨迹')
fig,axs=plt.subplots(1,2,figsize=(12,8))
half=(len(cases)+1)//2
for ax,rows in zip(axs,[cases[:half],cases[half:]]):
    ax.set_xlim(-.1,1.05);ax.set_ylim(-1,len(rows));ax.axis('off')
    for j,x in enumerate(rows):
        y=len(rows)-1-j
        ax.text(.01,y,x['scenario'],va='center',fontsize=9)
        ax.text(.74,y,x['result'],ha='center',va='center',fontsize=9,color=blue if x['result']=='PASS' else red)
        ax.text(1.02,y,x['final_action'],ha='right',va='center',fontsize=7.7,color=grey)
src=source(6,cases,['tests/owner_cases.csv','tests/owner_tests.py'])
save(6,'八路停止所有者的软件故障注入结果',fig,src,'PASS 表示该用例得到要求的状态和动作  ·  故障安全响应包括 STOP、HOLD 和 BLOCKED  ·  软件反馈')
(F/'figure_manifest.json').write_text(json.dumps(ledger,ensure_ascii=False,indent=2))
