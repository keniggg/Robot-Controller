"""Plot immutable wrist RGB and registered mask errors, with archived frame provenance."""
import argparse
import csv
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle, Patch
import numpy as np

from diagnose_contact_masks import PARENT, digest, load_mask, measures, ref, save


FOCUS=((340,'Before first breach'),(341,'First IoU breach'),(345,'New detector anchor'),
       (803,'Persistent mismatch begins'),(1000,'First contact-period exposure'),(1012,'Last contact-period exposure'))
PRED='#38bdf8'
TRUE='#6ee7a3'
FP='#ff654f'
FN='#d7a3ff'


def shade(ax, rgb, labels):
    ax.imshow(rgb)
    for mask, color in labels:
        ax.contourf(mask.astype(np.float32),levels=[.5,1.5],colors=[color],alpha=.53,antialiased=False)
        if mask.any() and not mask.all():
            ax.contour(mask.astype(np.float32),levels=[.5],colors=[color],linewidths=.46)


def picture(root,parent,out):
    cv2.setNumThreads(1)
    path=root/'results/diagnosis/pixel_quality_full.csv'
    with path.open(encoding='utf-8-sig',newline='') as stream:
        fields={int(r['frame_id']):r for r in csv.DictReader(stream) if r['method']=='V1'}
    out.mkdir(parents=True,exist_ok=True)
    for folder in ('thesis_png','thesis_pdf','numerical_sources'):
        (out/folder).mkdir(exist_ok=True)
    plt.rcParams.update({'font.family':'DejaVu Sans','pdf.fonttype':42,'savefig.dpi':180,
                         'axes.titlesize':12,'figure.facecolor':'white'})
    fig,ax=plt.subplots(len(FOCUS),4,figsize=(12.0,13.6))
    fig.subplots_adjust(left=.152,right=.978,bottom=.063,top=.905,hspace=.197,wspace=.175)
    fig.text(.031,.977,'Tracking mask errors across the sealed contact trial',
             color='#192335',fontsize=22,weight='bold',va='top')
    fig.text(.032,.950,'CONTACT-COOBS-01 wrist RGB  |  V1 candidate  |  simulation-derived visibility',
             color='#4d5c6f',fontsize=10.8,va='top')
    rec=[]
    for j,(fid,label) in enumerate(FOCUS):
        meta=fields[fid]
        rgb_path,_=ref(parent,meta['rgb_path'],meta['rgb_sha256'])
        bgr=cv2.imread(str(rgb_path),cv2.IMREAD_COLOR)
        rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        pred=load_mask(parent,{'path':meta['pred_path'],'sha256':meta['pred_sha256']})
        truth=load_mask(parent,{'path':meta['visible_truth_path'],'sha256':meta['visible_truth_sha256']})
        numbers,fp,fn=measures(pred,truth)
        if numbers['mask_iou']!=float(meta['mask_iou']):
            raise ValueError('Plotted mask values differ from sealed scored field')
        h,w=pred.shape
        v,u=np.nonzero(pred|truth)
        padx,pady=22,18
        x0,x1=max(0,int(u.min())-padx),min(w,int(u.max())+padx+1)
        y0,y1=max(0,int(v.min())-pady),min(h,int(v.max())+pady+1)
        ax[j,0].imshow(rgb)
        ax[j,0].add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,
                                   linewidth=1.18,edgecolor='#e8d37b'))
        section=np.s_[y0:y1,x0:x1]
        shade(ax[j,1],rgb[section],[(pred[section],PRED)])
        shade(ax[j,2],rgb[section],[(truth[section],TRUE)])
        shade(ax[j,3],rgb[section],[(fp[section],FP),(fn[section],FN)])
        for a in ax[j]:
            a.set_axis_off()
        box=ax[j,0].get_position()
        phase={
            'New detector anchor':'New detector\nanchor',
            'Persistent mismatch begins':'Persistent\nmismatch begins',
            'First contact-period exposure':'First contact-\nperiod exposure',
            'Last contact-period exposure':'Last contact-\nperiod exposure',
        }.get(label,label)
        fig.text(.026,box.y1-.004,phase,fontsize=9.3,weight='bold',va='top',color='#17243a')
        fig.text(.026,box.y1-.027,f"F{fid:04d}   {float(meta['sim_time_s']):.3f} s\n"
                 f"IoU {numbers['mask_iou']:.4f}\nFP {numbers['fp_px']:,}   FN {numbers['fn_px']:,}",
                 fontsize=8.7,va='top',linespacing=1.37,
                 color='#b13222' if numbers['mask_iou']<.50 else '#425166')
        rec.append(dict(frame_id=fid,stage=label,source_step=int(meta['source_step']),simulation_time_s=float(meta['sim_time_s']),
                        frame_uid=meta['exposure_uid'],method='V1',q1=meta['q1_state'],
                        source_group_id=meta['parent_source_group'],image_shape_hw=[h,w],
                        display_roi_xyxy_exclusive=[x0,y0,x1,y1],roi_is_figure_only=True,
                        raw_rgb={'path':meta['rgb_path'],'sha256':meta['rgb_sha256']},
                        raw_depth={'path':meta['depth_path'],'sha256':meta['depth_sha256']},
                        prediction={'path':meta['pred_path'],'sha256':meta['pred_sha256']},
                        offline_truth={'path':meta['visible_truth_path'],'sha256':meta['visible_truth_sha256']},
                        **numbers))
    labels=['Archived full wrist RGB','Candidate mask','Offline visible truth','False-positive / false-negative']
    for a,label in zip(ax[0],labels):
        box=a.get_position()
        fig.text((box.x0+box.x1)/2,.916,label,ha='center',color='#253549',fontsize=10.3,weight='bold')
    fig.legend(handles=[Line2D([0],[0],color='#bc9b40',lw=1.4,label='Display field used in detail columns'),
                        Patch(facecolor=PRED,label='Candidate'),Patch(facecolor=TRUE,label='Visible truth'),
                        Patch(facecolor=FP,label='False positive'),Patch(facecolor=FN,label='False negative')],
               loc='lower center',bbox_to_anchor=(.5,.029),ncol=5,frameon=False,fontsize=9.1)
    fig.text(.032,.024,'Pixel labels are offline only. F1000 is the first camera exposure after the physical contact event.',
             color='#4d5c6f',fontsize=9.1,va='top')
    artifacts=[]
    for ext,folder in (('png','thesis_png'),('pdf','thesis_pdf')):
        file=out/folder/f'F01_archived_mask_error_evidence.{ext}'
        metadata={'Title':'Sealed CONTACT-COOBS wrist mask tracking evidence','Author':'SIM-VT-QUALITY-03'}
        if ext=='pdf':
            metadata.update(CreationDate=None,ModDate=None)
        fig.savefig(file,metadata=metadata)
        artifacts.append({'path':f'figures/{folder}/{file.name}','sha256':digest(file)})
    plt.close(fig)
    source=out/'numerical_sources/F01_archived_mask_error_evidence.json'
    save(source,dict(parent_version=parent.name,simulation_derived=True,
                     score_table={'path':str(path.relative_to(root)),'sha256':digest(path)},
                     selection_scope='specified failure/recovery/contact audit windows, no regression selection',
                     diagnostic_iou_min=.50,exposures=rec))
    artifacts.append({'path':f'figures/numerical_sources/{source.name}','sha256':digest(source)})
    save(out/'F01_manifest.json',dict(figure_id='F01',version=root.name,source_parent_version=parent.name,
          script={'path':'source/plot_contact_pixel_error_evidence.py','sha256':digest(Path(__file__))},
          render_command='python3 -B source/plot_contact_pixel_error_evidence.py --root .',
          new_physical_steps=0,new_rendered_exposures=0,new_detector_calls=0,artifacts=artifacts))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--parent',type=Path)
    parser.add_argument('--output',type=Path)
    a=parser.parse_args()
    root=a.root.resolve(strict=True)
    picture(root,(a.parent or root.parent/PARENT).resolve(strict=True),(a.output or root/'figures').resolve())
