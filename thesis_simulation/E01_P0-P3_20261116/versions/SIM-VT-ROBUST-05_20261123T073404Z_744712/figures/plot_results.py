"""Rebuild paper figures from measured, archived and explicitly counterfactual data."""
import csv,hashlib,json,os
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
os.environ.setdefault('SOURCE_DATE_EPOCH','0')
R=Path(__file__).resolve().parents[1]; base=R/'figures'; data=base/'numerical_sources'
plt.rcParams.update({'font.sans-serif':['Noto Sans CJK JP','DejaVu Sans'],'figure.dpi':110,'savefig.dpi':180,
    'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'font.size':10,'pdf.fonttype':42})
blue='#176588';teal='#197b68';ochre='#ba6c2f';grey='#667783';red='#b32736';catalog=[]
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def read(name):
    with (R/name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def csvnum(stem,records):
    p=data/(stem+'.csv')
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    return p
def draw(stem,title,fig,records,inputs,note):
    src=csvnum(stem,records);fig.suptitle(title,fontsize=15,fontweight='bold',y=.975)
    fig.subplots_adjust(left=.11,right=.97,top=.81,bottom=.21,wspace=.35)
    fig.text(.11,.028,note,color='#414e54',fontsize=8.4)
    outputs=[('numeric',src)]
    for ext in ('png','pdf'):
        p=base/('thesis_'+ext)/(stem+'.'+ext);fig.savefig(p);outputs.append((ext,p))
    plt.close(fig)
    def item(p):return dict(path=str(p.relative_to(R)),sha256=sha(p))
    catalog.append(dict(id=stem,title=title,inputs=[item(R/n) for n in inputs],script=item(Path(__file__).resolve()),
        outputs={tag:item(p) for tag,p in outputs},interpretation=note))
def grid(ax):
    ax.grid(axis='y',alpha=.19);ax.set_axisbelow(True)
e=read('tracking_error/joint_phase_stats.csv')
sel=[r for r in e if r['series'] in ('OBSPOSE03','M3_INDEP','M3_REAPPEAR') and r['phase']=='ALL' and r['metric']=='e8']
fig,axes=plt.subplots(1,3,figsize=(10.5,4.2),sharey=True)
for ax,s in zip(axes,['OBSPOSE03','M3_INDEP','M3_REAPPEAR']):
    z=[r for r in sel if r['series']==s];x=np.arange(len(z))
    ax.vlines(x,[1000*float(r['signed_min']) for r in z],[1000*float(r['signed_max']) for r in z],color=blue,linewidth=2.6)
    ax.scatter(x,[1000*float(r['signed_min']) for r in z],s=13,color=blue);ax.scatter(x,[1000*float(r['signed_max']) for r in z],s=13,color=blue)
    ax.axhline(0,color=grey,lw=.7);ax.set_xticks(x,[r['joint'] for r in z]);ax.set_title(s+'  ·  '+z[0]['n']+' 步',fontsize=10);grid(ax)
axes[0].set_ylabel('实际位置减参考（mrad）')
draw('F01_joint_error','三个独立初始化的六轴有符号误差范围',fig,sel,['tracking_error/joint_phase_stats.csv'],'每条线分别连接单一试次该轴的最小和最大值。极值可能发生在不同采样步。')
f=read('finger_error/finger_phase_stats.csv'); labs=['OBSPOSE03','CONTROL_HANDOFF','CONTACT_COOBS','M3_INDEP','M3_REAPPEAR','G0','G1','G2','G3','G4']
z=[r for r in f if r['series'] in labs and r['phase']=='ALL' and r['metric'] in ('left_error','right_error')]
fig,ax=plt.subplots(figsize=(9.2,4.9));x=np.arange(len(labs))
for key,color,delta,label in [('left_error',blue,-.13,'左指'),('right_error',ochre,.13,'右指')]:
    rs=[next(r for r in z if r['series']==s and r['metric']==key) for s in labs]
    low=1000*np.array([float(r['signed_min']) for r in rs]);high=1000*np.array([float(r['signed_max']) for r in rs])
    ax.vlines(x+delta,low,high,color=color,lw=3,label=label);ax.scatter(x+delta,low,s=12,color=color);ax.scatter(x+delta,high,s=12,color=color)
ax.axhline(0,color=grey,lw=.8);ax.set_xticks(x,['OBS03','静止保持','COOBS','INDEP','重入画','G0','G1','G2','G3','G4']);ax.legend(ncol=2);ax.set_ylabel('实际滑轴位置减控制参考（mm）');grid(ax)
draw('F02_finger_error','夹指误差随参考和接触工况变化',fig,z,['finger_error/finger_phase_stats.csv'],'G0–G4 共用 r27 初态。COOBS 与 M3-ONLINE 的反馈相同，图中仅列 COOBS。纵轴为滑轴量。')
stop=read('stop_response/stop_metrics.csv');fig,axes=plt.subplots(1,2,figsize=(10.5,4.4))
short=[s['series'].replace('M3_','').replace('CONTACT_COOBS','COOBS') for s in stop];x=np.arange(len(short))
for ax,key,label,col in [(axes[0],'T3_T4_sim_ms','参考冻结至夹指速度资格（仿真 ms）',blue),(axes[1],'T1_to_T5_max_extra_joint_closure_mm','请求至观察结束的最大额外闭合（mm）',ochre)]:
    ax.bar(x,[float(s[key]) for s in stop],color=col,width=.67);ax.set_ylabel(label);ax.set_xticks(x,short,rotation=34,ha='right');grid(ax)
draw('F03_stop_response','八条夹指停闭记录的速度响应与额外闭合',fig,stop,['stop_response/stop_metrics.csv'],'记录来自 4 个来源谱系。夹指速度资格含 50 ms 驻留；图中均未测得运动中八轴的停止距离。')
vis=read('figures/numerical_sources/historical_visual_quality.csv');fig,axes=plt.subplots(1,2,figsize=(9.4,4.3))
x=np.arange(3);names=['ONLINE','INDEP','REAPPEAR']
for off,k,color,label in [(-.17,'median_m0',grey,'M0'),(.17,'median_m3',teal,'M3')]:
    axes[0].bar(x+off,[float(z[k]) for z in vis],width=.32,color=color,label=label)
axes[0].axhline(.5,color=red,linestyle='--',lw=1.1,label='IoU 0.50');axes[0].set_ylim(0,.84);axes[0].set_ylabel('接触曝光候选掩码的 IoU 中位数');axes[0].legend(ncol=3,fontsize=8)
a=axes[1];bars=a.bar(x,[float(z['qualified']) for z in vis],color=teal,width=.54);a.set_ylim(0,16);a.set_ylabel('合格接触曝光 / 各 13 帧')
for b,v in zip(bars,vis):a.text(b.get_x()+b.get_width()/2,b.get_height()+.45,v['qualified']+'/13',ha='center',fontsize=9)
for a in axes:a.set_xticks(x,names);grid(a)
draw('F04_visual_tactile','M3 在三条历史在线轨迹上的接触期表现',fig,vis,['thesis_summary/上游文件核验.csv','figures/numerical_sources/historical_visual_quality.csv'],'同一 carton 代理，不同观察与初始化。曝光按 ID 去重，各轨迹分别报告。')
seg=['source_to_A','A_to_W','W_to_B','B_hold']
nom=read('path_clearance/nominal_segment_minima.csv');pair=read('path_clearance/primary_paired_exact.csv')
z=[]
for s in seg:
    for field in ['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']:
        n=next(x for x in nom if x['segment']==s and x['field']==field)
        p=next(x for x in pair if x['segment']==s and x['field']==field)
        z.append(dict(segment=s,field=field,whole_segment_nominal_mm=n['minimum_nominal_grid_mm'],sampled_perturbed_mm=p['with_fingers_min_mm'],matched_steps=p['steps'],segment_intervals=p['expected_segment_steps']))
fig,axes=plt.subplots(1,2,figsize=(10.2,4.4))
for a,fields,ylab in [(axes[0],['Link7_table','Link8_table'],'至工作台（mm）'),(axes[1],['Link7_carton','Link8_carton'],'至 carton（mm）')]:
    for j,(field,col) in enumerate(zip(fields,[blue,ochre])):
        rs=[x for x in z if x['field']==field]
        a.plot(np.arange(4),[float(v['sampled_perturbed_mm']) for v in rs],marker=['o','s'][j],color=col,label=field.split('_')[0])
    a.set_xticks(np.arange(4),['源至A','A至W','W至B','B保持']);a.set_ylabel('已配对状态的最小净距'+ylab);a.legend();grid(a)
draw('F05_static_fcl','旧轨迹八轴误差映射至方法 B 后的静态 FCL 净距',fig,z,['path_clearance/nominal_segment_minima.csv','path_clearance/primary_paired_exact.csv'],'每段用已配对的 OBSPOSE03 历史误差。源至A 只覆盖前 22,835 步；点与点之间无动态量测。')
samples=read('stop_response/historical_stop_samples.csv');key='M3_INDEP';trace=[r for r in samples if r['series']==key]
m=next(r for r in stop if r['series']==key);t0=int(m['T1_step'])
pts=[dict(step=int(r['source_step']),elapsed_sim_ms=2*(int(r['source_step'])-t0),left_mm_s=1000*float(r['left_velocity_m_s']),right_mm_s=1000*float(r['right_velocity_m_s']),extra_closure_mm=1000*float(r['extra_closing_since_request_m'])) for r in trace]
fig,axes=plt.subplots(1,2,figsize=(9.7,4.3))
x=[r['elapsed_sim_ms'] for r in pts];t4=2*(int(m['T4_step'])-t0)
axes[0].plot(x,[r['left_mm_s'] for r in pts],color=blue,label='左指');axes[0].plot(x,[r['right_mm_s'] for r in pts],color=ochre,label='右指');axes[0].set_ylabel('滑轴速度（mm/s）');axes[0].legend();axes[1].plot(x,[r['extra_closure_mm'] for r in pts],color=teal);axes[1].set_ylabel('相对请求时刻的额外闭合（mm）')
for a in axes:
    a.axvline(t4,color=red,ls='--',lw=.9);a.axvline(0,color=grey,ls=':',lw=.9);a.set_xlabel('距停止请求的仿真时长（ms）');grid(a)
draw('F06_finger_drift','M3-INDEP 的冻结参考、速度衰减与后续漂移',fig,pts,['stop_response/historical_stop_samples.csv','stop_response/stop_metrics.csv'],'点线为停止请求，红虚线为历史夹指停稳资格首次确认。此处夹指开口取两滑轴坐标差。')
# Multi-source stress geometry from the final verified (non-interpolated) readback.
xrows=read('path_clearance/four_segments_summary.csv')
z=[r for r in xrows if r['field']=='world']
fig,ax=plt.subplots(figsize=(9.4,4.25));x=np.arange(4)
lo=np.array([float(r['all_mapped_8axis_grid_lower_mm']) for r in z]);hi=np.array([float(r['all_mapped_8axis_grid_upper_mm']) for r in z])
no=np.array([float(r['nominal_grid_min_mm']) for r in z])
ax.scatter(x+.17,no,marker='s',s=40,color=grey,label='名义参考的最小距离')
ax.vlines(x-.1,lo,hi,color=blue,lw=2.3);ax.scatter(x-.1,hi,facecolor='white',edgecolor=blue,marker='o',s=48,label='直接查询子集的最小值')
ax.scatter(x-.1,lo,marker='_',s=145,linewidths=2,color=red,label='离散压力筛查下界')
ax.set_xticks(x,['源起点至 A','A 至 W','W 至 B','B 保持']);ax.set_ylabel('机器人至环境的最小距离（mm）');ax.set_ylim(bottom=0,top=max(no)*1.42);ax.legend(ncol=3,loc='upper center',fontsize=9);grid(ax)
draw('F07_segment_stress','四段路径的名义几何与八轴离散压力筛查',fig,z,['path_clearance/four_segments_summary.csv','path_clearance/original_bound_vs_native_audit.json'],'误差转移保持同一步八轴关系。竖线是当前证据对离散最小值的范围，未测得方法 B 动态制动净距。')
arch=json.loads((R/'path_clearance/P3_figure_manifest.json').read_text())
def linked(path,h):return dict(path=path,sha256=h)
items={Path(path).suffix:linked(path,h) for path,h in arch['files'].items()}
catalog.append(dict(id=arch['figure_id'],title='A 至 W 途中 Link8 与 carton 的原生距离读数及独立网格对照',
    inputs=[linked(path,h) for path,h in arch['sources'].items()],script=items['.py'],
    outputs={'numeric':items['.csv'],'png':items['.png'],'pdf':items['.pdf']},
    interpretation='2,083 个 A→W 离散状态。微米级 FCL 读数仅作数值诊断。'))
(base/'figure_manifest.json').write_text(json.dumps(catalog,ensure_ascii=False,indent=2),encoding='utf-8')
print(len(catalog),'figures')
