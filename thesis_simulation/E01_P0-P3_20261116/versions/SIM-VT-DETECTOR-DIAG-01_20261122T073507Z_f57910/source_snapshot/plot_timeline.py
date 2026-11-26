from pathlib import Path
import json, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
root=Path(__file__).resolve().parents[1]
def draw(out):
    v=json.loads((root/'figures/numerical_sources/F05.json').read_text())
    f=v['frames'];t=np.array([x['sim_s'] for x in f]);touch=v['nonzero']
    fig,ax=plt.subplots(3,2,figsize=(12,6.4),sharex='col',gridspec_kw={'width_ratios':(2.2,1)})
    for j,(lo,hi) in enumerate(((-.3,96),(92,95.25))):
        a=ax[:,j];a[0].plot(t,[x['anchor_age_s'] for x in f],color='#1f618d',lw=1.2)
        for x in f:
            if lo<=x['sim_s']<=hi and x['previous_experiment_extra_call']:
                a[0].scatter(x['sim_s'],x['anchor_age_s'],color='#b44820',marker='x',s=48,label='Extra call on f1391',zorder=4)
        a[0].legend(loc='upper left',fontsize=8)
        for name,y,c,lab in [('original_schedule',2,'#798f99','YOLO called'),('original_anchor',1,'#076c69','Legal anchor')]:
            when=[r['sim_s'] for r in f if r[name]]
            a[1].scatter(when,[y]*len(when),s=5,color=c,marker='|')
        for m,h in [('V1',0),('V2',-.45)]:
            for s,c in [('VALID','#14765a'),('UNKNOWN','#df8e36'),('REJECTED','#9b4659')]:
                at=[r['sim_s'] for r in f if r['q2_'+m]==s];a[1].scatter(at,[h]*len(at),s=7,color=c,marker='|')
        a[1].set_yticks([-.45,0,1,2]);a[1].set_yticklabels(['Q2 V2','Q2 V1','Legal anchor','YOLO called'])
        for k,c in [('right','#804628'),('left','#378194')]:
            a[2].scatter([r['delivery_s'] for r in touch],[r[k] for r in touch],s=6,color=c,label=k)
        a[2].legend(fontsize=8);a[2].set_xlabel('Simulation time (s)');a[0].set_xlim(lo,hi)
        for item in a:item.grid(axis='x',alpha=.2)
    ax[0,0].set_title('Full recorded sequence',loc='left');ax[0,1].set_title('Final approach and contact',loc='left')
    ax[0,0].set_ylabel('Anchor age (s)');ax[2,0].set_ylabel('Abstract response\n(nonzero deliveries)')
    fig.suptitle('Detection history, Q2 state and tactile delivery',fontweight='bold')
    fig.text(.08,.035,'Q2: green = valid, amber = unknown, red = rejected. Tactile markers are the 87 original nonzero samples.')
    fig.text(.08,.006,'offline detector diagnostic  •  frozen model  •  simulation-derived  •  same physical source',fontsize=9)
    fig.tight_layout(rect=(0,.065,1,.96))
    for fmt in ('png','pdf'):
        d=out/('thesis_'+fmt);d.mkdir(parents=True,exist_ok=True)
        fig.savefig(d/('F05_anchor_and_touch.'+fmt),dpi=160,metadata={'CreationDate':None,'ModDate':None} if fmt=='pdf' else None)
    plt.close(fig)
if __name__=='__main__':draw(Path(sys.argv[1]) if len(sys.argv)>1 else root/'figures')
