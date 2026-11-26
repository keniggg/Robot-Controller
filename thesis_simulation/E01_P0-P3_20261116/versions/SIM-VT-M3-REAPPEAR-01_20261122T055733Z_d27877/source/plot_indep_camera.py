"""Render camera-condition and fresh anchor figures from hash-bound recorded arrays."""
import argparse
import json
from pathlib import Path
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np

from analyze_m3_online import binary, ref
from score_contact_coobs import digest, read, require, rows, save

LABEL='Simulation-derived · online-in-loop MuJoCo study · abstract tactile · independent initialization · same carton instance'


def asset(root, entry):
    path=Path(entry['path'])
    if path.is_absolute() and not path.is_file():
        i=next(i for i,part in enumerate(path.parts) if part.startswith('SIM-VT-M3-INDEP-01_'))
        path=root.joinpath(*path.parts[i+1:])
    path=(root/path).resolve(strict=True)
    require(root in path.parents and digest(path)==entry['sha256'],'Independent camera asset changed')
    return path


def save_group(fig,directory,code,data):
    fig.text(.5,-.035,LABEL,ha='center',fontsize=8,color='#475569')
    files=[]
    for sub,ext in (('thesis_png','.png'),('thesis_pdf','.pdf'),('numerical_sources','.json')):
        out=directory/sub/(code+ext)
        out.parent.mkdir(parents=True,exist_ok=True)
        require(not out.exists(),'Refuse to overwrite a figure')
        if ext=='.json':
            save(out,dict(figure=code,scope=LABEL,**data))
        else:
            meta={'Creator':'SIM-VT-M3-REAPPEAR-01'}
            if ext=='.pdf':
                meta.update(CreationDate=None,ModDate=None)
            fig.savefig(out,metadata=meta,dpi=185,bbox_inches='tight',pad_inches=.16)
        files.append(ref(directory,out))
    plt.close(fig)
    return dict(figure=code,artifacts=files)


def plot_geometry(root,receipt,output):
    data=read(receipt)
    selected=data['selected']
    old=data['previous']
    fig,axes=plt.subplots(1,3,figsize=(13.5,4.65),constrained_layout=True)
    fig.suptitle('Initial wrist observation condition',fontsize=15)
    ax=axes[0]
    for record,label,color in ((old,'M3-INDEP-01','#3467a1'),(selected,'Pre-registered wrist condition','#bd5f25')):
        pose=record['camera_pose']; xyz=np.array(pose['position_m'])*1000
        direction=np.array(pose['rotation_to_base_optical'])[:,2]*35
        ax.scatter(xyz[0],xyz[1],s=35,color=color,label=label)
        ax.arrow(xyz[0],xyz[1],direction[0],direction[1],color=color,width=.25,length_includes_head=True)
    ax.set(xlabel='World x (mm)',ylabel='World y (mm)',title='Optical center and forward direction',aspect='equal')
    ax.set_title('Optical center and forward direction',pad=17)
    ax.grid(alpha=.22)
    ax.xaxis.set_major_locator(MaxNLocator(3))
    ax.legend(fontsize=7,loc='upper center',bbox_to_anchor=(.5,-.19),frameon=False)
    a=selected['assets']
    rgb=plt.imread(asset(root,a['rgb'])); depth=np.load(asset(root,a['depth']),allow_pickle=False)
    projected=np.load(asset(root,a['projected']),allow_pickle=False)
    visible=np.load(asset(root,a['visible']),allow_pickle=False)
    axes[1].imshow(rgb)
    for mask,color in ((projected,'#f79832'),(visible,'#2dd4a5')):
        if np.any(mask) and not np.all(mask):
            axes[1].contour(mask,levels=[.5],colors=[color],linewidths=[1.0])
    axes[1].set_title('Settled-state geometry\nProjected outline / visible outline')
    axes[1].set_axis_off()
    usable=np.where(np.isfinite(depth)&(depth>0)&(depth<=2),depth,np.nan)
    pixels=usable[projected.astype(bool)]
    lim=np.nanpercentile(pixels,[5,95]) if len(pixels) and np.any(np.isfinite(pixels)) else [0,2]
    lo=float(lim[0]); hi=float(lim[1]); hi=max(hi,lo+1e-6)
    chart=axes[2].imshow(usable,cmap='viridis',vmin=lo,vmax=hi)
    axes[2].set_title('Raw wrist depth (m), target-range scale')
    axes[2].set_axis_off()
    fig.colorbar(chart,ax=axes[2],orientation='horizontal',pad=.05,shrink=.8)
    return save_group(fig,output,'F00_independent_camera_condition',dict(receipt=ref(root,receipt),
        status=data['status'],previous=old,selected=selected,geometry_only=True,
        normalized_display_m=[lo,hi]))


def plot_anchor(root,trial,output):
    frame=next(r for r in rows(trial/'vision/frames.jsonl') if r['accepted_detector_anchor'] and r['formal_run_exposure'])
    det=next(r for r in rows(trial/'vision/detections.jsonl') if r['frame_uid']==frame['frame_uid'])
    online=trial/'vision'
    mask=binary(online,det['mask'])
    rgb_path=asset(root,dict(path=str(online/frame['rgb_path']),sha256=frame['rgb_sha256']))
    depth_path=asset(root,dict(path=str(online/frame['depth_path']),sha256=frame['depth_sha256']))
    rgb=plt.imread(rgb_path)
    depth=np.load(depth_path,allow_pickle=False)
    fig,axes=plt.subplots(1,3,figsize=(12.5,4.65),constrained_layout=True)
    fig.suptitle(f"First fresh formal anchor · exposure {frame['frame_id']} · source step {frame['source_step']}",fontsize=14)
    for ax,title in zip(axes,('Raw RGB','Depth (m)','Frozen YOLO mask')):
        ax.set_title(title)
        ax.set_axis_off()
    axes[0].imshow(rgb)
    rr=depth[mask & np.isfinite(depth) & (depth>0)]
    lo,hi=np.percentile(rr,[5,95]) if len(rr) else [.03,2.]
    lo=float(lo); hi=max(float(hi),lo+1e-6)
    chart=axes[1].imshow(np.where((depth>0)&np.isfinite(depth),depth,np.nan),cmap='viridis',vmin=lo,vmax=hi)
    fig.colorbar(chart,ax=axes[1],orientation='horizontal',pad=.05,shrink=.8)
    axes[2].imshow(rgb)
    overlay=np.zeros((*mask.shape,4)); overlay[mask]=[.18,.83,.65,.44]
    axes[2].imshow(overlay)
    facts={k:frame.get(k) for k in ('frame_uid','frame_id','source_step','source_time_s','detection_status','capture_state_sha256')}
    return save_group(fig,output,'F05_first_formal_yolo_anchor',dict(exposure=facts,
        raw_rgb=ref(root,rgb_path),raw_depth=ref(root,depth_path),detector_mask=ref(root,online/det['mask']['path']),
        detection=det,normalized_display_m=[lo,hi],whole_raw_prediction_seal=ref(root,root/'audit/online_trial_prediction_seal.json')))


def render(root,trial,receipt,out):
    groups=[]
    if receipt:
        groups.append(plot_geometry(root,receipt,out))
    if trial and (trial/'vision/frames.jsonl').is_file() and any(r['accepted_detector_anchor']
         and r['formal_run_exposure'] for r in rows(trial/'vision/frames.jsonl')):
        groups.append(plot_anchor(root,trial,out))
    save(out/'camera_figure_manifest.json',dict(scope=LABEL,figure_count=len(groups),figures=groups,
        script=ref(root,Path(__file__).resolve()),new_detector_or_physical_calls=0))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path)
    p.add_argument('--rebuild',action='store_true')
    a=p.parse_args(); root=a.root.resolve(strict=True)
    receipts=(root/'audit/init/independent_camera_settled/camera_settled_receipt.json',
              root/'audit/init/independent_camera_geometry/camera_geometry_receipt.json')
    receipt=next((r for r in receipts if r.is_file()),None)
    if not a.rebuild:
        render(root,a.trial,receipt,root/'figures')
        return
    with tempfile.TemporaryDirectory(dir=root/'logs/tmp',prefix='camera_plot_rebuild_') as tmp:
        destination=Path(tmp)
        render(root,a.trial,receipt,destination)
        matches={}
        for f in sorted(p for p in destination.rglob('*') if p.is_file()):
            name=f.relative_to(destination).as_posix(); value=digest(f)
            require(value==digest(root/'figures'/name),'Camera figure differs: '+name)
            matches[name]=value
    save(root/'audit/camera_figure_rebuild.json',dict(status='PASS',matching_files=len(matches),files=matches))


if __name__=='__main__':
    main()
