"""Recreate the three engineering figures from archived native and numerical records."""
import json,csv,shutil
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

base=Path(__file__).resolve().parents[1]
out=base/'figures'
raw=out/'numerical_sources'
for folder in (raw,out/'png',out/'pdf'):
    folder.mkdir(exist_ok=True)
def rows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def save(name,fig):
    fig.tight_layout()
    for ext in ('png','pdf'):
        fig.savefig(out/ext/(name+'.'+ext),dpi=170,bbox_inches='tight')
    plt.close(fig)
def write(name,records):
    with (raw/name).open('w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader();w.writerows(records)
def local(name):
    return json.loads((base/name).read_bytes())

r=local('build/closed_audit.json')
ev=r['chronological_phase_durations_ms']
keys=['alloc_return','mj_step','mj_forwardSkip','mj_implicitSkip','mj_advance','step_return','free_return','TryCompile_return','mj_saveModel']
write('01_compiler.csv',[dict(event=k,elapsed_ms=ev[k]) for k in keys])
fig,ax=plt.subplots(figsize=(7.4,4))
ax.scatter([ev[x] for x in keys],np.arange(len(keys)),c='#12776d',s=35)
ax.plot([ev[x] for x in keys],np.arange(len(keys)),c='#6d948e',lw=.9)
ax.set(yticks=range(len(keys)),yticklabels=keys,xlabel='Elapsed monotonic time since first recorded event (ms)',title='One temporary compiler step in the observed build')
ax.invert_yaxis();ax.grid(axis='x',alpha=.22);save('01_compiler',fig)

rs=rows(base/'qualification/primary/fcl_native.csv')
roster={(x['i'],x['j']):x for x in rows(base/'validators/basis/pairs.csv')}
records=sorted([dict(geom_a=roster[(x['i'],x['j'])]['a'],geom_b=roster[(x['i'],x['j'])]['b'],clearance_mm=1000*float(x['clearance_m']),collision=int(x['collision'])) for x in rs],key=lambda x:x['clearance_mm'])
write('02_static_geometry.csv',records)
fig,(ax,bx)=plt.subplots(1,2,figsize=(9,3.8),gridspec_kw=dict(width_ratios=[1.3,1]))
ax.scatter(range(1,86),[x['clearance_mm'] for x in records],s=10,color='#226388')
ax.set(xlabel='Pair rank by increasing clearance',ylabel='Distance (mm, log scale)',yscale='log',title='85 required pairs')
subset=records[:6][::-1]
bx.barh(range(6),[x['clearance_mm'] for x in subset],color='#237b71')
bx.set(yticks=range(6),yticklabels=[x['geom_a']+' / '+x['geom_b'] for x in subset],xlabel='Distance (mm)',title='Six closest pairs')
fig.suptitle('Native FCL at one restored bench state');save('02_static_geometry',fig)

prefs=rows(base/'certificates/finite/247_prefix.csv')
numeric=[dict(prefix=int(x['prefix']),entry_ms=int(x['latest_entry_ns'])/1e6,hold_ms=int(x['latest_hold_end_ns'])/1e6) for x in prefs]
write('03_stop_branches.csv',numeric)
fig,ax=plt.subplots(figsize=(8,3.8))
for field,label,c in [('hold_ms','Qualified hold completed','#a75328'),('entry_ms','Terminal set entered','#226388')]:
    ax.step([x['prefix'] for x in numeric],[x[field] for x in numeric],where='mid',label=label,color=c,lw=1.5)
ax.set(xlabel='Stop prefix (one frozen reference sequence)',ylabel='Worst elapsed time after freeze (ms)',title='247 prefixes reconstructed from the archived enclosure graph')
ax.legend(frameon=False);ax.grid(alpha=.2);save('03_stop_branches',fig)
