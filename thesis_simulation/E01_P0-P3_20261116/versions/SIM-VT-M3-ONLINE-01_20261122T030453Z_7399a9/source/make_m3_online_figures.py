"""Build the four M3 online CONTACT evidence figure groups from sealed data."""
import argparse
import csv
from pathlib import Path
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from analyze_m3_online import binary, pinned, ref
from score_contact_coobs import digest, read, require, rows, save

BASE='#4477aa'
RECOVERED='#ee8833'
TRUTH='#228833'
ERROR='#aa3377'
TACTILE_L='#5e3c99'
TACTILE_R='#1b9e77'
CANDIDATE='#79b6d2'
QUALIFIED='#287c51'
SIGNATURE='Simulation-derived · online-in-loop MuJoCo · abstract tactile'

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlesize':10,
                     'axes.titleweight':'bold','axes.spines.top':False,'axes.spines.right':False})


def csv_rows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def number(raw):
    return float(raw) if raw not in ('',None) else None


def series(items, key):
    return [number(r[key]) for r in items]


def selected(rows_):
    good=[r for r in rows_ if r['truth_available']=='True' and r['m0_mask_path'] and r['m3_mask_path']]
    contact=[r for r in good if r['active_contact_at_exposure']=='True']
    if contact:
        ids=[contact[0],contact[len(contact)//2],contact[-1]]
        nearby=[r for r in good if int(r['source_step'])<int(contact[0]['source_step'])]
        if nearby:
            ids.insert(0,nearby[-1])
    elif good:
        ids=[good[0],good[len(good)//2],good[-1]]
    else:
        ids=[]
    return list({r['frame_uid']:r for r in ids}.values())


def groups(root):
    directory=root/'results/coobs'
    all_=csv_rows(directory/'exposure_evaluation.csv')
    return {m:[r for r in all_ if r['method']==m] for m in ('V1','V2')}


def checked_visual(root, trial, record):
    vision=trial/'vision'
    rgb_ref={'path':record['raw_rgb_path'],'sha256':record['raw_rgb_sha256']}
    raw=pinned(vision,rgb_ref)
    image=plt.imread(raw)
    def mask(name,path):
        return binary(path,{'path':record[name+'_mask_path'],'sha256':record[name+'_mask_sha256']})
    mask0=mask('m0',vision)
    mask3=mask('m3',vision)
    truth=mask('visibility',root)
    add=mask3 & ~mask0
    require(image.shape[:2]==truth.shape==mask0.shape==mask3.shape,'Figure image/masks misaligned')
    def counts(v):
        tp=int(np.count_nonzero(v&truth))
        fp=int(np.count_nonzero(v&~truth))
        fn=int(np.count_nonzero(~v&truth))
        return (tp,fp,fn)
    for arm,v in (('m0',mask0),('m3',mask3)):
        count=tuple(int(record[f'{arm}_{k}_px']) for k in ('tp','fp','fn'))
        require(counts(v)==count,'Figure raster score differs from recorded counts')
    return image,mask0,mask3,truth,add,dict(
        raw_rgb=ref(root,raw),m0=ref(root,vision/record['m0_mask_path']),m3=ref(root,vision/record['m3_mask_path']),
        visible_truth=ref(root,root/record['visibility_mask_path']),
        added_px=int(add.sum()),added_correct_px=int((add&truth).sum()),
        added_error_px=int((add&~truth).sum()),frame_uid=record['frame_uid'],
        source_step=int(record['source_step']),source_time_s=number(record['source_time_s']),
        m0_iou=number(record['m0_iou']),m3_iou=number(record['m3_iou']),
        phase=record['phase'])


def focus(rasters, margin=10):
    extent=np.nonzero(np.logical_or.reduce(rasters))
    h,w=rasters[0].shape
    if not len(extent[0]):
        return np.s_[:,:]
    y,x=extent
    return np.s_[max(0,int(y.min())-margin):min(h,int(y.max())+margin+1),
                 max(0,int(x.min())-margin):min(w,int(x.max())+margin+1)]


def tinted(im, mask, color):
    from matplotlib.colors import to_rgb
    result=im[:,:,:3].copy()
    result[mask]=.43*np.array(to_rgb(color))+.57*result[mask]
    return result


def outline(ax,mask,color,style='solid'):
    if np.any(mask) and np.any(~mask):
        ax.contour(mask,[.5],colors=[color],linewidths=.85,linestyles=style)


def footer(fig):
    fig.text(.5,.017,SIGNATURE,ha='center',fontsize=8,color='#444444')


def flow(root,trial,all_):
    sample=selected(all_['V1'])
    require(sample,'Online frames with true masks needed to generate the comparison figure')
    eligible=[r for r in sample if r['m3_update']=='True' and int(r['added_px'] or 0)>0]
    row=(eligible or sample)[0]
    im,m0,m3,truth,add,ids=checked_visual(root,trial,row)
    fig=plt.figure(figsize=(11,5.2))
    top=fig.add_axes([.055,.70,.90,.22])
    top.set_xlim(0,1); top.set_ylim(0,1); top.axis('off')
    names=[('Exposure','Registered RGB-D'),
           ('YOLO or Tracker','Detector anchor / base'),
           ('M3','Lab + RGB-D support'),
           ('Q1 and Q2','Independent arm states'),
           ('Result bus','Publish · receive · consume')]
    for i,(name,sub) in enumerate(names):
        pos=.10+i*.20
        top.text(pos,.54,f'{name}\n{sub}',ha='center',va='center',fontsize=9,
                 bbox={'boxstyle':'round,pad=.6','facecolor':'#e9f2f0','edgecolor':'#5c7f75'})
        if i<len(names)-1:
            top.annotate('',xy=(pos+.118,.54),xytext=(pos+.08,.54),arrowprops={'arrowstyle':'->','lw':1.1})
    crop=focus([m0,m3,truth])
    cells=[('Raw RGB crop',im),('Frozen tracker M0',tinted(im,m0,BASE)),
           ('M3 additions',tinted(im,add,RECOVERED)),('M3 and visible truth',tinted(im,m3,RECOVERED))]
    parts=[]
    for i,(title,pixel) in enumerate(cells):
        ax=fig.add_axes([.066+i*.227,.18,.196,.45])
        ax.imshow(pixel[crop]);ax.set_title(title);ax.axis('off')
        if i==3:
            outline(ax,truth[crop],TRUTH)
            outline(ax,m0[crop],BASE,'dotted')
        parts.append(title)
    fig.suptitle('M3 observation chain and recorded candidate on an actual exposure',fontsize=14,y=.98)
    fig.text(.5,.095,f"V1  |  frame {row['frame_id']}  |  {float(row['source_time_s']):.3f} s simulation  |  "
                    f"M0 IoU {float(row['m0_iou']):.3f}  |  M3 IoU {float(row['m3_iou']):.3f}  |  "
                     f"added pixels {int(row['added_px'] or 0):,}",ha='center')
    footer(fig)
    return fig,dict(actual_exposure=ids,panels=parts,display_crop_xyxy=[crop[1].start,crop[0].start,crop[1].stop,crop[0].stop],clock_capture_to_consume_end_ms=number(row['capture_to_consume_end_ms']))


def mask_examples(root,trial,all_):
    sample=selected(all_['V1'])
    require(sample,'No independently scored online images for mask example figure')
    fig,axs=plt.subplots(len(sample),4,figsize=(10.9,2.28*len(sample)+.8),squeeze=False)
    log=[]
    for i,row in enumerate(sample):
        im,m0,m3,truth,add,num=checked_visual(root,trial,row)
        sl=focus([m0,m3,truth])
        specs=[('Raw RGB crop',im),('Tracker M0',tinted(im,m0,BASE)),('M3',tinted(im,m3,RECOVERED)),
               ('Post-seal visible truth',tinted(tinted(im,add&truth,TRUTH),add&~truth,ERROR))]
        for j,(title,im_) in enumerate(specs):
            ax=axs[i,j];ax.imshow(im_[sl]);ax.set_xticks([]);ax.set_yticks([])
            if j==3:
                outline(ax,truth[sl],TRUTH); outline(ax,m3[sl],RECOVERED)
            if i==0:
                ax.set_title(title,pad=10)
            if j==0:
                mode='contact' if row['active_contact_at_exposure']=='True' else 'before contact'
                ax.set_ylabel(f"f{row['frame_id']}  {mode}\n{float(row['source_time_s']):.3f} s",fontsize=8)
            if j in (1,2):
                arm=f'm{3 if j==2 else 0}'
                ax.set_xlabel(f"IoU {float(row[arm+'_iou']):.3f}  |  FP {int(row[arm+'_fp_px']):,}  |  FN {int(row[arm+'_fn_px']):,}",
                              fontsize=8,labelpad=3)
        log.append({**num,'display_crop_xyxy':[sl[1].start,sl[0].start,sl[1].stop,sl[0].stop]})
    fig.suptitle('Contact-window mask evidence from the sealed online run (V1)',fontsize=14,y=.98)
    fig.subplots_adjust(left=.13,right=.97,bottom=.105,top=.91,wspace=.12,hspace=.40)
    fig.legend(handles=[Line2D([],[],color=TRUTH,label='Visible truth outline'),
                       Line2D([],[],color=RECOVERED,label='Online M3 outline'),
                       Patch(facecolor=TRUTH,label='Correct added pixels'),
                       Patch(facecolor=ERROR,label='Added false positives')],
               loc='lower center',bbox_to_anchor=(.5,.034),ncols=4,frameon=False)
    footer(fig)
    return fig,dict(examples=log,method='V1',selection='last pre-contact, first/middle/last evaluable contact exposures if available')


def quality(root,trial,all_):
    chosen=all_['V1']
    latency=csv_rows(root/'results/coobs/online_latency_by_exposure.csv')
    fig,axes=plt.subplots(6,1,sharex=True,figsize=(11,10.6),gridspec_kw={'height_ratios':[1,1,1,1,1.35,1.05]})
    at=series(chosen,'source_time_s')
    axes[0].plot(at,series(chosen,'m0_iou'),label='M0 shadow',color=BASE,lw=1)
    axes[0].plot(at,series(chosen,'m3_iou'),label='M3 result',color=RECOVERED,lw=1)
    axes[0].axhline(.5,ls=':',color='#555555',label='Evaluation threshold',lw=.8)
    axes[0].set_ylabel('Mask IoU');axes[0].set_ylim(0,1.03)
    axes[0].legend(ncols=3,loc='lower left',frameon=False)
    for c,k,axis in [(TRUTH,'tp',axes[1]),(ERROR,'fp',axes[2]),(BASE,'fn',axes[3])]:
        axis.plot(at,series(chosen,f'm0_{k}_px'),color=c,ls='--',label='M0',lw=1)
        axis.plot(at,series(chosen,f'm3_{k}_px'),color=c,label='M3',lw=1)
        axis.set_ylabel(f'{k.upper()} pixels')
        axis.legend(loc='upper left',ncols=2,frameon=False)
    keys=('m0_q1_state','m0_q2_state','m3_q1_state','m3_q2_state')
    mapping={'VALID':TRUTH,'REJECTED':ERROR,'UNKNOWN':'#b39b57','UNCERTAIN':'#b39b57','':'#c6c6c6'}
    for i,key in enumerate(keys):
        axes[4].scatter(at,[i]*len(chosen),s=4,color=[mapping.get(r[key],'#c6c6c6') for r in chosen],clip_on=False)
    axes[4].set_yticks(range(len(keys)),('M0 Q1','M0 Q2','M3 Q1','M3 Q2'))
    axes[4].set_ylim(-.7,3.7)
    axes[4].set_ylabel('Gate states')
    axes[4].legend(handles=[Patch(facecolor=c,label=k) for k,c in [('VALID',TRUTH),('REJECTED',ERROR),
                    ('UNCERTAIN / UNKNOWN','#b39b57')]],loc='upper center',ncols=3,frameon=False)
    for tag,color,label in [('detector_scheduled',BASE,'Detector scheduled'),('tracking_only',RECOVERED,'Tracking only')]:
        local=[x for x in latency if x['group']==tag and x['capture_to_consume_end_ms']]
        if local:
            axes[5].scatter(series(local,'source_time_s'),series(local,'capture_to_consume_end_ms'),label=label,
                           color=color,s=7,alpha=.7)
    axes[5].set_ylabel('Capture → consume end\nwall time (ms)')
    axes[5].set_xlabel('Simulation time (s)')
    axes[5].legend(loc='upper left',ncols=2,frameon=False)
    contact=[number(r['source_time_s']) for r in chosen if r['active_contact_at_exposure']=='True']
    for ax in axes:
        ax.grid(axis='x',alpha=.23)
        if len(contact)>1:
            ax.axvspan(contact[0],contact[-1],color=TRUTH,alpha=.09)
    fig.subplots_adjust(left=.12,right=.97,bottom=.085,top=.92,hspace=.25)
    fig.suptitle('Mask accuracy, frozen gate states and real processing latency (V1)',fontsize=14,y=.97)
    footer(fig)
    keep=('frame_uid','frame_id','source_step','source_time_s','m0_iou','m3_iou','m0_tp_px','m3_tp_px','m0_fp_px','m3_fp_px','m0_fn_px','m3_fn_px',
          'active_contact_at_exposure',*keys)
    return fig,dict(rows=[{k:r[k] for k in keep} for r in chosen],latency=latency,contact_source_times_s=contact)


def synchronization(root,trial,all_):
    results=root/'results/coobs'
    events=read(results/'events_timeline.json')
    labels={'first_guarded_pad_force':'Guarded pad force','first_nonzero_tactile_delivery':'Nonzero tactile delivery',
            'unilateral_closure_paused':'Pause','r0_contact_confirmed':'R0 confirmation','physical_stop_confirmed':'Verified stop',
            'hold_reference_written':'Hold reference write','stop_request_origin':'Stop request'}
    items=[]
    for key,label in labels.items():
        record=events.get(key)
        if not record:
            continue
        when=record.get('simulation_time_s',record.get('delivery_time_s'))
        if when is not None:
            items.append(dict(event=key,label=label,sim_s=when,original=record))
    touch=[r for r in rows(trial/'tactile/abstract_deliveries.jsonl') if r['response_class']=='valid_nonzero']
    overlap=[r for r in csv_rows(results/'coobservation_segments.csv') if r['arm']=='M3']
    anchors=[r for r in all_['V1'] if r['accepted_detector_anchor']=='True']
    decision_window=[r['sim_s'] for r in items]
    vision_min=min((number(r['source_time_s']) for r in all_['V1']),default=0)
    vision_max=max((number(r['source_time_s']) for r in all_['V1']),default=1)
    t0=max(vision_min,min(decision_window,default=vision_max)-.24)
    t1=max(t0+.2,vision_max+.14)
    # On a failed/aborted capture, display only the observed final one-second window.
    if not decision_window:
        t0=max(vision_min,vision_max-1.)
    fig,axes=plt.subplots(3,1,sharex=True,figsize=(11.7,7.6),gridspec_kw={'height_ratios':[1.0,.85,1.26]})
    raw=[r for r in rows(trial/'tactile/abstract_deliveries.jsonl') if t0<=r['delivery_time_s']<=t1]
    for side,color in [('left',TACTILE_L),('right',TACTILE_R)]:
        chosen=[r for r in raw if r[f'valid_{side}']]
        if chosen:
            axes[0].plot([r['delivery_time_s'] for r in chosen],[r[side] for r in chosen],'.-',lw=.75,ms=3,
                         label=f'{side.capitalize()} response',color=color)
    axes[0].set_ylabel('Abstract tactile\nresponse (a.u.)')
    if raw:
        axes[0].legend(frameon=False,loc='upper left',ncols=2)
    marks=[r for r in all_['V1'] if t0<=float(r['source_time_s'])<=t1]
    axes[1].scatter(series(marks,'source_time_s'),[0]*len(marks),marker='|',color=BASE,s=72,label='Actual RGB-D exposure')
    for j,method in enumerate(('V1','V2')):
        for band in [r for r in overlap if r['method']==method]:
            start,end=number(band['start_sim_time_s']),number(band['end_sim_time_s'])
            yy=1+j
            color=QUALIFIED if band['kind']=='qualified_coobs' else CANDIDATE
            axes[1].broken_barh([(start,end-start)],(yy-.30,.54 if band['kind']=='qualified_coobs' else .64),
                               facecolors=color,alpha=.91)
    axes[1].set_yticks([0,1,2],('Exposures','V1 overlap','V2 overlap'));axes[1].set_ylim(-.55,2.55)
    axes[1].legend(handles=[Patch(facecolor=CANDIDATE,label='Online candidate'),
                            Patch(facecolor=QUALIFIED,label='Independent IoU-qualified')],frameon=False,loc='upper left',ncols=2)
    axes[2].set_ylim(-.5,max(1.,len(items)-.35))
    ordered=sorted(items,key=lambda x:x['sim_s'])
    axes[2].set_yticks(range(len(ordered)),[x['label'] for x in ordered])
    for i,item in enumerate(ordered):
        t=item['sim_s']
        for ax in axes[:2]:
            ax.axvline(t,color='#7d7d7d',alpha=.45,lw=.75,ls=':')
        axes[2].plot(t,i,'o',color='#444444',ms=4)
        axes[2].annotate(f'{t:.3f} s',(t,i),xytext=(6,0),textcoords='offset points',ha='left',va='center',fontsize=8)
    if not ordered:
        axes[2].text(.5,.45,'No recorded contact or stop event',ha='center',transform=axes[2].transAxes)
    axes[2].set_xlabel('Simulation time (s)');axes[2].set_xlim(t0,t1)
    for ax in axes:
        ax.grid(axis='x',alpha=.23)
    fig.subplots_adjust(left=.205,right=.965,bottom=.092,top=.91,hspace=.34)
    fig.suptitle('Online visual delivery, tactile delivery and physical stopping',fontsize=14,y=.96)
    footer(fig)
    return fig,dict(tactile_visible_window=raw,qualified_and_candidate_intervals=overlap,
                    guard_and_stop_events=items,display_time_window_s=[t0,t1],
                    actual_nonzero_touch_count=len(touch),latest_detector_anchors=[r['frame_uid'] for r in anchors[-10:]],
                    exposure_source_times_s=series(marks,'source_time_s'))


def render(root,trial,output):
    scores=root/'results/coobs'
    outputs=['exposure_evaluation.csv','contact_exposure_evaluation.csv','online_latency_by_exposure.csv',
             'coobservation_segments.csv','events_timeline.json','coobservation_summary.json']
    run_seal=ref(root,root/'audit/online_prediction_seal.json')
    all_=groups(root)
    common=[ref(root,scores/n) for n in outputs]
    common.extend([ref(root,trial/'tactile/abstract_deliveries.jsonl'),ref(root,trial/'vision/frames.jsonl')])
    figs=[]
    for alias,fn in zip(('F01_online_flow','F02_contact_raster_comparison','F03_mask_quality_latency',
                         'F04_visual_tactile_stop_timeline'),(flow,mask_examples,quality,synchronization)):
        fig,data=fn(root,trial,all_)
        files={}
        for group,suffix in [('thesis_png','.png'),('thesis_pdf','.pdf'),('numerical_sources','.json')]:
            name=Path(group)/(alias+suffix)
            p=output/name
            p.parent.mkdir(exist_ok=True,parents=True)
            require(not p.exists(),'Refuse to overwrite figure artifact')
            if suffix=='.json':
                save(p,dict(figure=alias,scope=SIGNATURE,source_receipts=common,
                            online_prediction_seal=run_seal,numerical=data))
            else:
                meta={'Creator':'SIM-VT-M3-ONLINE-01'}
                if suffix=='.pdf':
                    meta.update(CreationDate=None,ModDate=None)
                fig.savefig(p,dpi=185,metadata=meta)
            files[name.as_posix()]=digest(p)
        plt.close(fig)
        figs.append(dict(figure=alias,artifacts=[dict(path=k,sha256=v) for k,v in files.items()]))
    save(output/'figure_manifest.json',dict(figure_count=len(figs),scope=SIGNATURE,
         figures=figs,source_code=ref(root,Path(__file__).resolve(strict=True)),source_receipts=common,online_prediction_seal=run_seal,
         no_new_physics=True,independent_visibility_only_after_seal=True))


def rebuild(root,trial,first):
    with tempfile.TemporaryDirectory(prefix='m3_figures_',dir=root/'logs/tmp') as tmp:
        forest=Path(tmp)
        render(root,trial,forest)
        matches={}
        for src in sorted(p for p in forest.rglob('*') if p.is_file()):
            key=src.relative_to(forest)
            a=digest(src); b=digest(first/key)
            require(a==b,f'Rebuilt figure differed: {key}')
            matches[key.as_posix()]=b
        require(len(matches)==13,'Four groups and one manifest expected')
    save(root/'audit/m3_online_figure_rebuild.json',dict(status='PASS',matching_files=len(matches),
        files=matches,no_online_recompute=True,no_new_physics=True,scope='same environment deterministic scientific plots only'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    p.add_argument('--rebuild',action='store_true')
    a=p.parse_args()
    d=a.root.resolve(strict=True)
    trial=(d/a.trial).resolve(strict=True)
    if a.rebuild:
        rebuild(d,trial,d/'figures')
    else:
        render(d,trial,d/'figures')
