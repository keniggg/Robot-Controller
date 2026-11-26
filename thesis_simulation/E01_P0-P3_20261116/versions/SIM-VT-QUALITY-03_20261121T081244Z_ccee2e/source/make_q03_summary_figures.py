"""Make the sealed-data Q03 timeline and quality comparison using no renderer."""
import argparse
import csv
from collections import defaultdict
import datetime
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


COLORS={'Q0':'#263653','Q1':'#007E83','Q-age':'#9B6114','Q2':'#C13C62','ALL_REJECT':'#7F8494'}
ALIASES={'AllReject':'ALL_REJECT','all_reject':'ALL_REJECT','Q-age':'Q-age','Q0':'Q0','Q1':'Q1','Q2':'Q2','ALL_REJECT':'ALL_REJECT'}
METADATA={'CreationDate':datetime.datetime(2026,1,1,tzinfo=datetime.timezone.utc),'Creator':'Frozen Q03 figure rebuild'}
SCORE='results/regression_metrics/regression_exposure_results.csv'
GATE='results/regression_metrics/regression_gate_metrics.csv'


def file_ref(root,path,relative_to=None):
    path=Path(path)
    return dict(path=path.relative_to(relative_to or root).as_posix(),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def table(file):
    with file.open(encoding='utf-8-sig',newline='') as s:
        return list(csv.DictReader(s))


def as_float(value):
    return float(value) if value not in (None,'','None','null') else np.nan


def state(value):
    return {'VALID':2,'UNKNOWN':1,'UNCERTAIN':1,'REJECTED':0}.get(value,-1)


def nice(s):
    return s.replace('CONTACT-COOBS-01','CONTACT').replace('assumed_detector_delivery_gap','1 s gap').replace('nominal_online','native')


def parts(root,out,fig,stem,source,measures,description):
    pic=out/'thesis_png'/f'{stem}.png'
    pdf=out/'thesis_pdf'/f'{stem}.pdf'
    metric=out/'numerical_sources'/f'{stem}.json'
    for p in (pic,pdf,metric):
        p.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(pic,dpi=230,metadata={'Software':'Q03 reproducible archived-data plotting'})
    fig.savefig(pdf,metadata=METADATA)
    plt.close(fig)
    metric.write_text(json.dumps(measures,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    return dict(id=stem[:3],scope='simulation-derived sealed frames; offline causal replay',
        description=description,png=file_ref(root,pic,out),pdf=file_ref(root,pdf,out),
        numerical_source=file_ref(root,metric,out),
        inputs=[file_ref(root,root/p) for p in source],
        script=file_ref(root,Path(__file__).resolve()),rebuild='python3 -B source/make_q03_summary_figures.py --root . --output <directory>')


def contact_panel(root,out,rows):
    chosen=[r for r in rows if r['method']=='V1' and 'contact-coobs' in r['sequence'].lower()]
    if not chosen:
        chosen=[r for r in rows if r['method']=='V1' and r['sequence'].lower() in ('contact','contact_coobs','contact_coobs_01')]
    if not chosen:
        raise ValueError('CONTACT source group missing')
    chosen.sort(key=lambda r:int(r['frame_id']))
    assert len(chosen)==1013
    fig,ax=plt.subplots(4,1,figsize=(11.3,8.3),sharex=True,gridspec_kw={'height_ratios':[2,1.5,1.2,1.8]})
    fig.subplots_adjust(left=.104,right=.976,top=.875,bottom=.109,hspace=.23)
    fig.text(.104,.957,'From local tracking consistency to region mismatch',size=19,fontweight='bold')
    fig.text(.104,.922,'CONTACT-COOBS-01 · V1 · frozen RGB-D and delivered detector messages · offline replay',size=9,color='#47516A')
    t=np.array([as_float(r['source_time_s']) for r in chosen])
    iou=np.array([as_float(r['iou']) for r in chosen])
    features=[json.loads(r['q2_features_json'] or '{}') for r in chosen]
    support=np.array([as_float(f.get('supported_target_fraction')) for f in features])
    context=np.array([as_float(f.get('supported_context_fraction')) for f in features])
    anchor=np.array([as_float(r['last_detector_anchor_age_s']) for r in chosen])
    ax[0].plot(t,iou,color='#263653',lw=1.3,label='Visible-mask IoU')
    ax[0].axhline(.5,color='#9D363B',ls='--',lw=1.05)
    ax[0].set_ylim(0,1.02)
    ax[0].set_ylabel('Offline IoU')
    ax[1].plot(t,support,label='Target appearance',color='#007E83',lw=1)
    ax[1].plot(t,context,label='Context appearance',color='#C13C62',lw=1)
    ax[1].axhline(.5,color='#63748A',ls='--',lw=.8)
    ax[1].set_ylim(0,1.02)
    ax[1].legend(frameon=False,loc='upper right',ncol=2,fontsize=7.8)
    ax[1].set_ylabel('Region fraction')
    ax[2].plot(t,anchor,color='#9B6114',lw=1.1)
    ax[2].set_ylabel('Anchor age (s)')
    track=[('Q0','q0_state'),('Q1','q1_state'),('Q-age','q_age_state'),('Q2','q2_state')]
    for row,(name,key) in enumerate(track):
        level=len(track)-row-1
        values=np.array([state(r[key]) for r in chosen])
        for state_value, marker, alpha in ((2,'s',1.),(1,'^',.7),(0,'|',.75)):
            subset=values==state_value
            ax[3].scatter(t[subset], np.full(subset.sum(),level), marker=marker,
                    c=COLORS[name] if state_value==2 else '#9B8AA3' if state_value==1 else '#C6CAD4',
                    alpha=alpha,s=10 if state_value!=0 else 40,linewidths=.5)
    ax[3].set_yticks(range(len(track)),[p[0] for p in reversed(track)])
    ax[3].set_ylim(-.5,3.5)
    ax[3].set_xlabel('Recorded simulation time (s)')
    ax[3].legend(handles=[Line2D([],[],marker='s',mec='none',mfc='#54708A',ls='none',label='Accepted'),
                      Line2D([],[],marker='^',mec='none',mfc='#9B8AA3',ls='none',label='Unknown'),
                      Line2D([],[],marker='|',c='#9BA3B4',ls='none',label='Rejected')],frameon=False,fontsize=7.5,
                 ncol=3,loc='upper left',bbox_to_anchor=(0,-.33))
    labeled={int(r['frame_id']):float(r['source_time_s']) for r in chosen if int(r['frame_id']) in (341,345,803,1000,1012)}
    for p in ax:
        for i in (341,803):
            p.axvline(labeled[i],color='#8D8294',alpha=.7,lw=.7)
        p.axvspan(labeled[1000],labeled[1012],facecolor='#F3CE8C',alpha=.45,zorder=-1)
        p.grid(axis='y',alpha=.15)
        p.spines['top'].set_visible(False)
        p.spines['right'].set_visible(False)
    ax[0].set_xlim(t.min(),t.max()+.08)
    ymin,ymax=ax[0].get_ylim()
    for i,alignment,dy in ((341,'right',0),(345,'left',0),(803,'center',0),(1000,'right',0)):
        if i in (341,345):
            bump=-.33 if i==341 else .35
        else:
            bump=-.18 if i==1000 else 0
        ax[0].text(labeled[i]+bump,ymax*1.018,
                   {341:'341 · first miss',345:'345 · new seed',803:'803 · sustained miss',1000:'contact exposures'}[i],
                   ha=alignment,va='bottom',fontsize=7.2,color='#465470')
    number=[]
    for r,f in zip(chosen,features):
        k=('sequence','observation_branch','method','frame_id','frame_uid','source_step','source_time_s',
           'iou','q0_state','q1_state','q_age_state','q2_state','last_detector_anchor_age_s','candidate_sha256')
        number.append({**{key:r[key] for key in k},'target_fraction':f.get('supported_target_fraction'),
             'context_fraction':f.get('supported_context_fraction'),'raw_rgb_sha256':r.get('rgb_sha256')})
    return parts(root,out,fig,'F02_quality_timeline',[SCORE,'configs/q2_region_support.json'],
                 dict(actual_source_markers=labeled,exposures=number),
                 'Contact elapsed IoU, target and local context appearance support, detector age and gate states')


def comparisons(root,out,records):
    env=defaultdict(list)
    for r in records:
        env[(r['sequence'],r.get('branch',r.get('observation_branch')))].append(r)
    n=len(env)
    if n==0:raise ValueError('No scored regression sequences')
    columns=3
    nr=(n+columns-1)//columns
    fig,axes=plt.subplots(nr,columns,sharex=True,sharey=True,figsize=(12,3.1*nr+1.15),squeeze=False)
    fig.subplots_adjust(left=.09,right=.977,top=.855,bottom=.145,wspace=.22,hspace=.34)
    fig.text(.09,.958,'False acceptance and retained usable masks',fontsize=19,fontweight='bold')
    fig.text(.09,.922,'Fixed IoU ≥ 0.50 · one point per method and gate · equal-value markers may coincide',fontsize=9,color='#47516A')
    numbers={}
    for ax,((sequence,branch), vals) in zip(axes.ravel(),env.items()):
        prefix=nice(sequence)
        caption=nice(branch or '')
        first=vals[0]
        ax.set_title(f'{prefix}  /  {caption}\nGood n={first["good_candidates"]} · bad n={first["bad_candidates"]}',fontsize=9.3,loc='left')
        for m in sorted(vals,key=lambda x:x['method'],reverse=True):
            key=ALIASES.get(m['policy'],m['policy'].upper())
            marker='s' if m['method']=='V1' else 'o'
            x=as_float(m['good_retention'])
            y=as_float(m['bad_accepted_rate'])
            ax.scatter(x*100 if np.isfinite(x) else -12,y*100 if np.isfinite(y) else -12,
               marker=marker,s=24 if m['method']=='V1' else 57,
               color=COLORS[key],edgecolors='white' if m['method']=='V1' else COLORS[key],
               facecolors=COLORS[key] if m['method']=='V1' else 'none',linewidths=1.)
        ax.spines['right'].set_visible(False)
        ax.spines['top'].set_visible(False)
        ax.grid(axis='both',color='#C5CBD6',alpha=.45,linewidth=.55)
        ax.axhline(0,color='#8894AA',linewidth=.55)
        ax.set_xlim(-16,105)
        ax.set_ylim(-20,108)
        ax.set_yticks([-12,0,50,100],['n/a','0','50','100'])
        ax.set_xticks([-12,0,50,100],['n/a','0','50','100'])
        numbers[f'{sequence}|{branch}']=vals
    for a in axes.ravel()[n:]:
        a.set_axis_off()
    fig.text(.55,.081,'Qualified candidates retained (%)',ha='center',fontsize=10)
    fig.text(.026,.5,'Unqualified candidates accepted (%)',rotation=90,va='center',fontsize=10)
    order=('Q0','Q1','Q-age','Q2','ALL_REJECT')
    handles=[Line2D([],[],color=COLORS[q],marker='s',ls='none',label=q.replace('_',' ').title() if q=='ALL_REJECT' else q) for q in order]
    handles.extend([Line2D([],[],marker='s',c='#526683',ls='none',label='V1'),
                    Line2D([],[],marker='o',mfc='none',c='#526683',ls='none',label='V2')])
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.55,.011),ncol=7,fontsize=8,frameon=False)
    return parts(root,out,fig,'F03_gate_tradeoff',[GATE],numbers,
                 'Bad-accept rate versus retention of IoU-qualified candidates across all input branches')


if __name__=='__main__':
    entries=argparse.ArgumentParser(description=__doc__)
    entries.add_argument('--root',type=Path,required=True)
    entries.add_argument('--output',type=Path)
    args=entries.parse_args()
    root=args.root.resolve(strict=True)
    out=(args.output or root/'figures').resolve()
    out.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.size':9,'figure.facecolor':'#FFFFFF','text.color':'#182941'})
    entries=[contact_panel(root,out,table(root/SCORE)),comparisons(root,out,table(root/GATE))]
    (out/'summary_figure_manifest.json').write_text(json.dumps(dict(figures=entries,
                 output_paths_relative_to='figures/'),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
