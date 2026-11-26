"""Create and independently rebuild the RGB comparison, candidate cascade and score/geometry plots."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm
import numpy as np
from PIL import Image

D=Path(__file__).resolve().parents[1]
TAG='offline detector diagnostic   •   frozen model   •   simulation-derived   •   same physical source'
NAMES=('F01_archived_rgb','F02_candidate_stages','F03_score_and_visibility')
MARINE='#26628a'; ORANGE='#ce6c39'; GREEN='#21836f'
def table(p):
    with p.open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,data):
    p.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=1)+'\n',encoding='utf-8')
def inputs():
    data=table(D/'detection_score_vs_visibility.csv')
    stage={r['frame_id']:r for r in table(D/'detector_stage_audit.csv')}
    by_id={int(r['frame_id']):r for r in data}
    f1=[{k:by_id[i][k] for k in ('frame_id','simulation_time','group','rgb_path','rgb_sha256','original_schedule','original_anchor')} for i in (303,304,411,975,1391,1411,1417,1423)]
    f2=[]
    for row in data:
        s=stage[row['frame_id']]
        rec={k:row[k] for k in ('frame_id','group','max_carton_score','best_matching_score','max_score_box_iou','legal_anchor_diagnostic')}
        for k in ('decoded_candidates','after_conf','nms_input','after_nms','nonempty_native_masks'):
            rec[k]=int(s[k])
        f2.append(rec)
    f3=[{k:r[k] for k in ('frame_id','group','visible_pixels','visible_bbox_w_px','visible_bbox_h_px','in_frame_full_projection_fraction','max_carton_score','mean_colour_distance_Lab')} for r in data]
    return f1,f2,f3

def frame_axes(ax,n):
    ax.spines['right'].set_visible(False)
    ax.spines['top'].set_visible(False)
    ax.grid(axis='y',alpha=.19)
    ax.set_xlim(-.7,n-.3)
def images(data):
    fig,axs=plt.subplots(2,4,figsize=(12.3,5.7))
    for ax,row in zip(axs.flat,data):
        path=Path(row['rgb_path'])
        assert sha(path)==row['rgb_sha256']
        with Image.open(path) as im: ax.imshow(im.convert('RGB'))
        state='archived anchor' if row['original_anchor']=='True' else ('scheduled miss' if row['original_schedule']=='True' else 'unscheduled')
        ax.set_title('f%s   |   %.3f s\n%s'%(row['frame_id'],float(row['simulation_time']),state),fontsize=9,loc='left')
        ax.set_axis_off()
    fig.suptitle('Wrist RGB at reference, approach and contact exposures',x=.03,ha='left',fontsize=15)
    fig.subplots_adjust(left=.03,right=.99,top=.85,bottom=.08,hspace=.36,wspace=.08)
    return fig

def cascade(data):
    fig,axs=plt.subplots(2,1,figsize=(11.8,6.3),sharex=True,gridspec_kw={'height_ratios':[1.15,1.]})
    x=np.arange(len(data))
    raw=np.array([float(r['max_carton_score']) for r in data])
    matched=[float(r['best_matching_score']) if r['best_matching_score'] else np.nan for r in data]
    a=axs[0];a.plot(x,raw,'o-',c=MARINE,lw=1,ms=5,label='Highest class score (all decoded boxes)')
    a.plot(x,matched,marker='s',ls='none',markerfacecolor='none',color=ORANGE,ms=8,label='Highest score among boxes with visible-box IoU ≥ 0.50')
    a.axhline(.5,color='#292929',ls='--',lw=1,label='Frozen confidence threshold')
    a.set_yscale('log');a.set_ylim(3e-7,2.1);a.set_ylabel('Carton score (log scale)')
    a.legend(ncol=2,fontsize=8,loc='upper right');frame_axes(a,len(data))
    for boundary in (3.5,10.5):
        a.axvline(boundary,color='#777',lw=.8,ls=':')
    fields=[('decoded_candidates','Decoded'),('after_conf','After confidence'),('nms_input','NMS input'),('after_nms','NMS output'),('nonempty_native_masks','Nonempty masks')]
    arr=np.array([[r[k] for r in data] for k,_ in fields])
    a=axs[1]
    a.imshow(np.log1p(arr),aspect='auto',cmap='Blues',interpolation='nearest')
    for rr,line in enumerate(arr):
        for col,value in enumerate(line):
            a.text(col,rr,str(value),ha='center',va='center',fontsize=6.3,color='white' if value>500 else '#052234')
    a.set_yticks(range(len(fields)),[n for _,n in fields],fontsize=8)
    a.set_xticks(x,['f'+r['frame_id'] for r in data],rotation=52,ha='right',fontsize=8)
    a.set_xlim(-.5,len(data)-.5)
    a.set_xlabel('Original exposure ID  |  selected exposures shown at equal spacing')
    fig.suptitle('Scores and counts along the frozen detection chain',x=.03,ha='left',fontsize=15)
    fig.subplots_adjust(left=.13,right=.98,top=.91,bottom=.21,hspace=.09)
    return fig

def visibility(data):
    fig,axes=plt.subplots(1,2,figsize=(11.5,4.9))
    groups=[('reference','Reference',MARINE,'o'),('precontact','Approach',ORANGE,'s'),('contact','Contact',GREEN,'^')]
    for ax,field,label in [(axes[0],'visible_pixels','Visible target pixels in original RGB'),(axes[1],'in_frame_full_projection_fraction','In-frame fraction of full geometric projection')]:
        for key,title,color,marker in groups:
            selected=[r for r in data if r['group']==key]
            ax.scatter([float(r[field]) for r in selected],[float(r['max_carton_score']) for r in selected],label=title,s=53,marker=marker,color=color,alpha=.78,edgecolor='white',linewidth=.55)
        ax.axhline(.5,color='#474747',lw=1,ls='--',label='Frozen threshold')
        ax.set_yscale('log');ax.set_ylim(2e-5,2.8);ax.set_ylabel('Highest decoded carton score (log scale)');ax.set_xlabel(label)
        ax.spines['right'].set_visible(False);ax.spines['top'].set_visible(False);ax.grid(alpha=.16)
    axes[0].legend(fontsize=8,loc='center right')
    fig.suptitle('Visible area and camera cropping versus detector score',x=.04,ha='left',fontsize=15)
    fig.subplots_adjust(left=.078,right=.985,top=.88,bottom=.18,wspace=.24)
    return fig

def render(root):
    paths=[]
    for n,records,f in zip(NAMES,inputs(),(images,cascade,visibility)):
        src=root/'numerical_sources'/(n+'.json')
        src.parent.mkdir(exist_ok=True,parents=True)
        write(src,dict(scope=TAG,records=records))
        fig=f(json.loads(src.read_text())['records'])
        fig.text(.03,.018,TAG,fontsize=8,color='#404c54')
        png=root/'thesis_png'/(n+'.png');pdf=root/'thesis_pdf'/(n+'.pdf')
        png.parent.mkdir(exist_ok=True,parents=True);pdf.parent.mkdir(exist_ok=True,parents=True)
        fig.savefig(png,dpi=175)
        fig.savefig(pdf,metadata={'CreationDate':None,'ModDate':None})
        plt.close(fig)
        paths.extend([src,png,pdf])
    return {p.relative_to(root).as_posix():sha(p) for p in paths}

def main():
    assert (D/'audit/detector_prediction_seal.json').is_file()
    root=D/'figures'
    first=render(root)
    with TemporaryDirectory(dir=D/'results/visibility') as tmp:
        assert first==render(Path(tmp))
    write(D/'results/visibility/figure_manifest.json',dict(files=first,independent_rebuild='9/9 byte identical',
           generator='source_snapshot/visibility_figures.py',generator_sha256=sha(Path(__file__)),source_tables={x:sha(D/x) for x in ('detection_score_vs_visibility.csv','detector_stage_audit.csv','frame_manifest.csv')}))
if __name__=='__main__': main()
