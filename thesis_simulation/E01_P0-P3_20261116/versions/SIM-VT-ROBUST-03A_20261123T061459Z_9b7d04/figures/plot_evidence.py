"""Plot file-only state provenance and paired native static distances, without importing the simulator."""
import csv
import hashlib
import json
import os
from pathlib import Path
D=Path(__file__).resolve().parent;root=D.parent
os.environ['MPLCONFIGDIR']=str(D/'local_plot_cache')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
def table(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
figdir=D/'thesis_png';pdf=D/'thesis_pdf';nums=D/'numerical_sources'
for folder in [figdir,pdf,nums]:folder.mkdir(exist_ok=True)
def write(name,rows):
    with (nums/name).open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
registry=[]
def finish(fig,name,inputs,tables):
    fig.savefig(figdir/(name+'.png'),bbox_inches='tight',dpi=170)
    fig.savefig(pdf/(name+'.pdf'),bbox_inches='tight')
    plt.close(fig)
    paths=inputs+[nums/s for s in tables]+[Path(__file__).resolve(),figdir/(name+'.png'),pdf/(name+'.pdf')]
    registry.append(dict(figure=name,sha256={p.relative_to(root).as_posix():sha(p) for p in paths}))
# Keep the readback categories in native state order. Empty ACT, USERDATA and PLUGIN consume no slots.
fs=root/'state_semantics/state_fields.csv'
rows=table(fs)
field=next(k for k in rows[0] if k in ('field','enum','state_field'))
num=next(k for k in rows[0] if k in ('size','count','length','n','width'))
components=[dict(field=r[field].replace('mjSTATE_',''),count=int(r[num])) for r in rows]
assert sum(i['count'] for i in components)==146
write('state_layout.csv',components)
fig,ax=plt.subplots(figsize=(8.5,3.8))
nonempty=[r for r in components if r['count']]
colors=[{'TIME':'#707c82','WARMSTART':'#856299','CTRL':'#b94928','QPOS':'#126b75','QVEL':'#126b75'}.get(r['field'],'#769ab0') for r in nonempty]
bars=ax.bar(range(len(nonempty)),[r['count'] for r in nonempty],color=colors)
for bar,r in zip(bars,nonempty):
    ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+1.2,str(r['count']),ha='center',fontsize=9)
ax.set_xticks(range(len(nonempty)));ax.set_xticklabels([r['field'].replace('_','\n') for r in nonempty],fontsize=8)
ax.set_ylim(0,82);ax.set_ylabel('Serialized binary64 values');ax.set_title('The 146-value integration snapshot',loc='left',fontweight='bold')
fig.text(.02,.015,'Archived MuJoCo 3.2.3 state. CTRL = 8 servo references; WARMSTART = 14 solver values. ACT contains zero values.',fontsize=8)
fig.tight_layout(rect=(0,.08,1,1))
finish(fig,'fig01_state_layout',[fs],['state_layout.csv'])
source=root/'finger_certificate/paired_distance_changes.csv'
changes=table(source)
stats=[]
stations=sorted({int(x['row']) for x in changes})
for station in stations:
    chunk=[r for r in changes if int(r['row'])==station and r['relation']=='world']
    assert len(chunk)==65
    values=[float(r['change_um']) for r in chunk]
    stats.append(dict(row=station,comparisons=len(values),low_um=min(values),high_um=max(values),nominal_um=float(next(r['change_um'] for r in chunk if r['error']=='nominal')),bound_um=float(chunk[0]['translation_bound_um'])))
write('world_distance_change_by_station.csv',stats)
fig,ax=plt.subplots(figsize=(8.5,3.9))
x=np.arange(len(stats));bounds=stats[0]['bound_um']
ax.axhspan(-bounds,bounds,color='#edf2ef');ax.axhline(0,color='#636a6d',lw=.8)
for i,r in enumerate(stats):
    ax.vlines(i,r['low_um'],r['high_um'],color='#007b73',lw=4,label='Range over 65 arm conditions' if i==0 else None)
ax.scatter(x,[r['nominal_um'] for r in stats],c='#b84728',s=28,label='Nominal arm state',zorder=4)
ax.set_xticks(x);ax.set_xticklabels([str(i) for i in stations]);ax.set_ylim(-.69,.6);ax.set_ylabel('Change in minimum world clearance (µm)')
ax.set_xlabel('Row of the frozen Method B trajectory');ax.set_title('Effect of holding both fingers at the measured source offset',loc='left',fontweight='bold')
ax.legend(loc='lower center',ncol=2,frameon=False,fontsize=8)
fig.text(.02,.015,'6 interior stations × (nominal + 64 signed-box corners). Shading shows the geometric displacement bound.',fontsize=8)
fig.tight_layout(rect=(0,.06,1,1))
finish(fig,'fig02_paired_FCL',[source,root/'finger_certificate/paired_sample_receipt.json'],['world_distance_change_by_station.csv'])
(D/'figure_manifest.json').write_text(json.dumps(registry,ensure_ascii=False,indent=2)+'\n')
