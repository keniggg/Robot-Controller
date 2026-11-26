"""Rebuild thesis figures from sealed observations. No renderer or inference imports."""
import csv
import hashlib
import json
from pathlib import Path
import os
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'audit/mpl_cache'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from make_windows_handoff import file_digest

DATA=ROOT/'figures/numerical_sources'
OUT=ROOT/'figures'
PARENT=ROOT.parent/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
CAPTION='simulation-derived  •  online-in-loop MuJoCo  •  controlled operational observation comparison\nsame carton instance  •  frozen detector  •  intended no-contact experiment; guarded stop before exposure'
COL={'A':'#28658a','B':'#c65e31'}
def read(p): return json.loads(p.read_text())
def lines(p): return [json.loads(s) for s in p.read_text().splitlines() if s.strip()] if p.is_file() else []
def table(p):
    if not p.is_file():return []
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def number(v):return np.nan if v in ('',None,'NA','N/A','None','null') else float(v)
def good(v):return str(v).lower() in ('true','1','yes')
def at(path,base):
    p=Path(path)
    for candid in (ROOT/p,base/p):
        if candid.is_file():return candid
    raise FileNotFoundError(path)
def target(g):
    return np.array(g['camera_world_m'])+np.array(g['rotation_world_from_optical_cv'])@g['target_optical_xyz_m']
def ff(p):
    t=p.resolve()
    return dict(path=os.path.relpath(p,ROOT),sha256=file_digest(t)[1])
def draw():
    frames_file=next(iter(sorted((ROOT/'raw/physics').glob('**/vision/frames.jsonl'))),None)
    frames=lines(frames_file) if frames_file else []
    frame_by_id={str(r['frame_id']):r for r in frames}
    det_file=ROOT/'results/formal_detection.csv'
    sc_file=ROOT/'supervision/frame_scores.csv'
    quality_file=ROOT/'results/formal_quality.csv'
    br_file=ROOT/'supervision/branch_scores.csv'
    scores=table(sc_file); stages=table(det_file);quality=table(quality_file);branches=table(br_file)
    frozen_a=PARENT/'geometry/new_A_frozen.json';frozen_b=PARENT/'geometry/B_candidate_details.json'
    frozen={'A':read(frozen_a)['A'],'B':read(frozen_b)['B-OP-compromise-925-0']['B']}
    selected={s:next((f for f in frames if f['pose']==s),None) for s in ('A','B')}
    out=[]
    def save(fig,tag,title,data,inputs):
        source=DATA/(tag+'.json')
        source.write_text(json.dumps(dict(scientific_title=title,data=data,inputs=[ff(p) for p in dict.fromkeys(inputs) if p and p.is_file()]),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        fig.suptitle(title,fontsize=14,weight='bold',x=.08,ha='left')
        fig.text(.08,.015,CAPTION,fontsize=7,color='#3d4c55')
        fig.subplots_adjust(left=.095,bottom=.14,right=.96,top=.84,hspace=.40,wspace=.31)
        pp=[OUT/'thesis_png'/(tag+'.png'),OUT/'thesis_pdf'/(tag+'.pdf')]
        for p in pp:fig.savefig(p,dpi=170,facecolor='white')
        plt.close(fig)
        out.append(dict(id=tag,source=ff(source),outputs=[ff(p) for p in pp],script=ff(Path(__file__)),actual_exposures=len(frames)))
    plt.rcParams.update({'font.size':9,'axes.spines.right':False,'axes.spines.top':False,'axes.titlelocation':'left','figure.facecolor':'white'})
    f=plt.figure(figsize=(9.2,5.8)); ax=f.add_subplot(121,projection='3d'); bx=f.add_subplot(122)
    for s,g in frozen.items():
        cam=1000*np.array(g['camera_world_m']);obj=1000*target(g)
        ax.scatter(*cam,color=COL[s],s=37,label=s+' frozen pose')
        ax.plot(*np.stack((cam,obj),axis=1),color=COL[s],lw=1)
        act=selected[s]
        if act:
            actpos=1000*np.array(act['camera_pose']['position_m'])
            ax.scatter(*actpos,color=COL[s],marker='x',s=60,label=s+' exposure')
        poly=np.array(g['full_projection_polygon_px']);p=np.vstack([poly,poly[0]])
        bx.plot(*p.T,color=COL[s],label=s+f"  {100*g['fov_ratio']:.1f}%")
    ax.scatter(*obj,color='#292d30',marker='s',s=18);ax.set(xlabel='world x (mm)',ylabel='world y (mm)',zlabel='world z (mm)')
    ax.legend(fontsize=7);bx.add_patch(Rectangle((-.5,-.5),653,489,fill=False,color='#61676b',linewidth=1))
    bx.invert_yaxis();bx.set_aspect('equal');bx.set(xlabel='u (px)',ylabel='v (px)',title='Frozen full projections');bx.legend()
    save(f,'F1_pose_projection','Wrist poses and expected carton projection',{'frozen':frozen,'exposure_cameras':{s:r['camera_pose'] if r else None for s,r in selected.items()}},[frozen_a,frozen_b,frames_file])
    if frames:
        figs,axes=plt.subplots(2,2,figsize=(9,7))
        inputs=[frames_file];meta=[]
        for j,(s,r) in enumerate(selected.items()):
            if not r:
                for k in (0,1):axes[j,k].set_axis_off()
                continue
            rgb=at(r['rgb_path'],frames_file.parent);depth=at(r['depth_path'],frames_file.parent);inputs.extend([rgb,depth])
            axes[j,0].imshow(np.asarray(Image.open(rgb)));dep=np.load(depth)
            m=axes[j,1].imshow(np.where((dep>0)&np.isfinite(dep),dep,np.nan),vmin=0,vmax=.5,cmap='viridis')
            figs.colorbar(m,ax=axes[j,1],shrink=.75,label='m')
            for k,t in enumerate(('wrist RGB','metric depth (0–0.5 m display)')):
                axes[j,k].set(title=f"{s}  ·  frame {r['frame_id']}  ·  {t}");axes[j,k].axis('off')
            meta.append({k:r[k] for k in ('frame_uid','source_step','pose','camera_intrinsics','rgb_sha256','depth_sha256')})
        save(figs,'F2_rgb_depth','Paired wrist RGB and metric depth',meta,inputs)
    if scores:
        f,axes=plt.subplots(1,2,figsize=(9,4.9));inputs=[sc_file];meta=[]
        for a,(s,r) in zip(axes,selected.items()):
            a.axis('off')
            if not r:continue
            row=next(x for x in scores if str(x['frame_id'])==str(r['frame_id']))
            gt=at(row['visible_mask_path'],sc_file.parent);pr=at(row['projected_mask_path'],sc_file.parent);inputs.extend([gt,pr])
            def raster(p):
                return np.load(p).astype(bool) if p.suffix=='.npy' else np.asarray(Image.open(p)).astype(bool)
            gt_mask=raster(gt);pr_mask=raster(pr)
            display=np.zeros((*gt_mask.shape,3),np.uint8)+30
            display[pr_mask]=[222,161,74];display[gt_mask]=[49,166,172]
            a.imshow(display);a.set_title(f"{s}: {100*number(row['fov_ratio']):.2f}% in frame\n{row['visible_pixels']} visible target pixels")
            meta.append(row)
        save(f,'F3_visibility','Target projection (ochre) and visible target (teal)',meta,inputs)
    if stages:
        f,(ax,bx)=plt.subplots(1,2,figsize=(9.6,4.7))
        for s in ('A','B'):
            rr=[r for r in stages if r['pose']==s];x=np.arange(1,len(rr)+1)
            ax.plot(x,[number(r['full_max']) for r in rr],'.-',label=s,color=COL[s],ms=8)
            counts=np.array([[number(r[k]) for k in ('decoded','after_conf','after_nms','native_masks')] for r in rr])
            if len(rr):bx.plot(np.arange(4),counts.mean(axis=0),'o-',color=COL[s],label=s)
        ax.axhline(.5,ls='--',lw=1,c='0.4');ax.set(ylim=(-.03,1.03),xlabel='exposure within pose',ylabel='highest carton score');ax.legend()
        bx.set_xticks(range(4),['decoded','conf','NMS','mask']);bx.set_yscale('symlog',linthresh=1);bx.set(ylabel='mean candidates per exposure');bx.legend()
        save(f,'F4_detector','Frozen YOLO confidence and candidate filtering',stages,[det_file])
    if scores and quality:
        f,axes=plt.subplots(2,4,figsize=(11,5.9));inputs=[sc_file,quality_file,frames_file];meta=[]
        for j,(s,r) in enumerate(selected.items()):
            for ax in axes[j]:ax.axis('off')
            if not r:continue
            rgb=at(r['rgb_path'],frames_file.parent);im=np.asarray(Image.open(rgb));inputs.append(rgb)
            gtrow=next(x for x in scores if str(x['frame_id'])==str(r['frame_id']));gt=at(gtrow['visible_mask_path'],sc_file.parent)
            inputs.append(gt);g=raster(gt)
            for k,t in enumerate(('RGB','M0','M3','visible supervision')):
                ax=axes[j,k];ax.imshow(im);ax.set_title(f'{s}  ·  {t}')
                if k==3:mask=g
                elif k in (1,2):
                    row=next((x for x in quality if str(x['frame_id'])==str(r['frame_id']) and x['method']=='V2' and x['branch']==t),None)
                    if not row or not good(row['mask_present']):
                        ax.set_title(s+'  ·  '+t+' unavailable');continue
                    path=at(row['mask_path'],quality_file.parent);inputs.append(path)
                    with np.load(path) as z:mask=z[row['mask_key']].astype(bool)
                    meta.append(row)
                else:continue
                if mask.any():ax.contour(mask.astype(float),levels=[.5],colors=['#2ff5d5'],linewidths=.8)
        save(f,'F5_masks','Wrist RGB, V2 branch masks and independent supervision',meta,inputs)
    if scores and stages:
        f,axes=plt.subplots(2,2,figsize=(9.5,6.4));idx={str(r['frame_id']):r for r in stages}
        for s in ('A','B'):
            rr=[r for r in scores if r['pose']==s];x=np.arange(1,len(rr)+1)
            for ax,key,lab in [(axes[0,0],'mask_iou','detector mask IoU'),(axes[0,1],'target_depth_ratio','visible target depth validity'),(axes[1,0],'fp','false-positive mask pixels'),(axes[1,1],'fn','false-negative mask pixels')]:
                ax.plot(x,[number(r[key]) for r in rr],'o-',color=COL[s],label=s,ms=4);ax.set(ylabel=lab,xlabel='exposure within pose')
            axes[0,0].plot([],[],label=f"{s}: {sum(good(idx[str(r['frame_id'])]['legal_anchor']) for r in rr)}/{len(rr)} anchors",color=COL[s]) 
        axes[0,0].set_ylim(-.04,1.04);axes[0,1].set_ylim(-.04,1.04);axes[0,0].legend(fontsize=7)
        save(f,'F6_outcomes','Anchor counts, detector mask errors and depth support',scores,[sc_file,det_file,br_file])
    (OUT/'figure_manifest.json').write_text(json.dumps({'drawn':out,'requested_groups':6,'actual_frames':len(frames),'unavailable':[n for n in range(1,7) if not any(it['id'].startswith('F'+str(n)+'_') for it in out)]},indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':draw()
