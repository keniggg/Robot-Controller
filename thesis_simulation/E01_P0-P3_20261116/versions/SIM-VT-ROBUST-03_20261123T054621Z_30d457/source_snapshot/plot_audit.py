"""Rebuild both figures from the current readback and independently sealed parent station table."""
import csv
import json
import os
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
F=ROOT/'figures'
OUT=F/'numerical_sources'
V=ROOT/'source_snapshot/sealed_inputs/SIM-VT-ROBUST-02_20261123T031125Z_069836'
def table(path):
    with path.open(encoding='utf-8-sig') as stream: return list(csv.DictReader(stream))
def csv_out(name,rows):
    with (OUT/name).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def save(fig,name):
    for folder,ext in [('thesis_png','png'),('thesis_pdf','pdf')]:
        fig.savefig(F/folder/(name+'.'+ext),dpi=190,bbox_inches='tight')
    plt.close(fig)
plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,
                     'axes.titlesize':11,'axes.labelsize':9,'font.size':9,'pdf.fonttype':42})
receipt=json.loads((ROOT/'restored_state/recovery_receipt.json').read_text())
sha=receipt['model_sha256']
ctrl=receipt['source_ctrl']; actual=receipt['ctrl_after_forward']
rows=[dict(axis=('J'+str(i+1)) if i<6 else ['Left','Right'][i-6],
           archived=x if i<6 else x*1000,readback=actual[i] if i<6 else actual[i]*1000,
           unit='rad' if i<6 else 'mm',vector_index=44+i) for i,x in enumerate(ctrl)]
csv_out('fig01_control_fields.csv',rows)
fig,(a,b)=plt.subplots(1,2,figsize=(8.5,3.5),gridspec_kw={'width_ratios':[2.7,1]})
for ax,r,unit in [(a,rows[:6],'rad'),(b,rows[6:],'mm')]:
    x=np.arange(len(r)); z=[i['archived'] for i in r]
    ax.vlines(x,0,z,color='#7eacbb',linewidth=2.5);ax.axhline(0,color='#9ca3af',lw=.8)
    ax.scatter(x,z,marker='o',s=44,color='#006475',label='Sealed servo reference',zorder=3)
    ax.scatter(x,[i['readback'] for i in r],marker='x',s=36,color='#a63d19',label='Zero-write readback',zorder=4)
    ax.set_xticks(x);ax.set_xticklabels([i['axis'] for i in r]);ax.set_ylabel('Control reference ('+unit+')')
    ax.margins(x=.16,y=.18)
a.legend(loc='lower center',fontsize=8,frameon=False)
fig.suptitle('Eight control fields prevent exact restoration at the source state',x=.05,ha='left',fontweight='bold')
fig.text(.05,.015,'128 archived steps  |  0 new steps  |  138 of 146 values identical immediately after the masked import',fontsize=8)
fig.tight_layout(rect=(0,.07,1,.93))
save(fig,'fig01_state_readback')
profile=[i for i in table(V/'collision_analysis/station_profile_final.csv') if i['method']=='B' and i['category']=='nominal']
points=[]
for i in profile:
    points.append(dict(leg=int(i['segment']),elapsed=float(i['final_complete_elapsed_s']),
        world_mm=float(i['lowest_world_mm']),self_mm=float(i['lowest_self_mm']),
        link8_carton_mm=float(i['Link8_carton_min_mm']),link8_worktable_mm=float(i['Link8_table_min_mm']),
        evidence='ROBUST-02 archived nominal static query',q8='frozen two-finger reference'))
points.sort(key=lambda r:(r['leg'],r['elapsed']))
bounds=json.loads((V/'collision_analysis/precision_frontier_B.json').read_text())['lower_m'][0]*1000
csv_out('fig02_archived_stations.csv',points)
csv_out('fig02_archived_bound.csv',[dict(lower_mm=bounds,source='ROBUST-02 precision_frontier_B.json lower_m[0]')])
fig,(ax,ax2)=plt.subplots(2,1,figsize=(8.6,5.7),sharex=True,gridspec_kw={'height_ratios':[2.2,1]})
for leg in (0,1):
    p=[i for i in points if i['leg']==leg]; t=[i['elapsed'] for i in p]
    for col,color,lb,mark in [('link8_carton_mm','#007a75','Link8 / carton','o'),('link8_worktable_mm','#a24b1b','Link8 / worktable','s')]:
        ax.plot(t,[i[col] for i in p],c=color,lw=1.3,marker=mark,ms=2.4,label=lb if leg==0 else None)
    ax2.plot(t,[i['self_mm'] for i in p],color='#435b9b',lw=1.5,marker='.',ms=3)
ax.axhline(bounds,color='#252a32',ls='--',lw=.9,label='Archived all-path robust lower bound')
for t,lab in [(points[0]['elapsed'],'A'),(max(p['elapsed'] for p in points if p['leg']==0),'Midpoint'),(points[-1]['elapsed'],'B')]:
    ax.axvline(t,color='#b4bdc5',lw=.6); ax2.axvline(t,color='#b4bdc5',lw=.6)
    ax.annotate(lab,(t,.98),xycoords=('data','axes fraction'),va='top',ha='center',fontsize=8)
ax.margins(y=.22);ax.legend(frameon=False,fontsize=8,loc='lower center',ncol=2)
ax.set_ylabel('Clearance (mm)');ax2.set_ylabel('Self clearance (mm)');ax2.set_xlabel('Elapsed time on archived reference (s)')
fig.suptitle('Method B transition in the sealed certificate',x=.06,ha='left',fontweight='bold')
fig.text(.06,.017,'ROBUST-02 nominal station samples and certified bound. No new transition state queried or executed.',fontsize=8)
fig.tight_layout(rect=(0,.045,1,.95))
save(fig,'fig02_archived_method_B')
