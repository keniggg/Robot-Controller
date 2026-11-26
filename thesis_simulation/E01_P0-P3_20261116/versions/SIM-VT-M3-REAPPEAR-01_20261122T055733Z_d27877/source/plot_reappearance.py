"""Publication figures from current phase and raster evidence; generate no new observations."""
import argparse
import csv
from pathlib import Path
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from analyze_m3_online import pinned
from make_m3_online_figures import synchronization,groups
import make_m3_online_figures as inherited
import plot_indep_camera as camera
from score_contact_coobs import digest,read,require,save

LABEL='Simulation-derived · online-in-loop MuJoCo · same carton instance · new independent initialization · full out-of-frame and reappearance'
camera.LABEL=LABEL
inherited.SIGNATURE=LABEL
OUT='FULLY_OUT_OF_FRAME'
PART='PARTIALLY_OUT_OF_FRAME'

def csv_rows(p):
    with p.open(encoding='utf-8-sig',newline='') as stream:
        return list(csv.DictReader(stream))

def num(v):
    return float(v) if v not in (None,'') else np.nan

def asset(parent,path,sha):
    return pinned(parent,dict(path=path,sha256=sha))

def png(root,entry):
    return plt.imread(asset(root,entry['raw_rgb'],entry['raw_rgb_sha256']))

def depth(root,entry):
    return np.load(asset(root,entry['raw_depth'],entry['raw_depth_sha256']),allow_pickle=False)

def rasters(root,vision,r,name):
    if name=='truth':
        return np.load(asset(root,r['visible_gt_path'],r['visible_gt_sha256']),allow_pickle=False).astype(bool)
    if not r[f'v1_{name}_mask']:
        return None
    return np.load(asset(vision,r[f'v1_{name}_mask'],r[f'v1_{name}_sha256']),allow_pickle=False).astype(bool)

def overlay(ax,pixels,layer,color,text):
    ax.imshow(pixels)
    if layer is not None and layer.any():
        rgba=np.zeros((*layer.shape,4));rgba[layer]=color
        ax.imshow(rgba)
    else:
        ax.text(.03,.07,text,color='white',backgroundcolor='#293343',transform=ax.transAxes,fontsize=8)

def sequence(root,vision,records,summary):
    by={int(r['frame_id']):r for r in records}
    def item(k):
        x=summary.get(k)
        return by[x['frame_id']] if x else None
    out0=item('first_outside'); out1=item('last_outside')
    approach=[r for r in records if r['planned_section']=='exit_fov' and r['geometry_state']==PART and
              (not out0 or int(r['frame_id'])<int(out0['frame_id']))]
    middle=by[(int(out0['frame_id'])+int(out1['frame_id']))//2] if out0 and out1 else None
    group=[('Initial',records[0]),('Partial exit',approach[len(approach)//2] if approach else None),
           ('Entirely outside',middle),('First re-entry',item('first_reentry')),('New anchor',item('guard_accepted_anchor'))]
    fig,axes=plt.subplots(len(group),2,figsize=(8.8,13),constrained_layout=True,squeeze=False)
    fig.suptitle('Recorded wrist RGB-D through field-of-view loss and return',fontsize=13)
    heights=[]
    for i,(label,r) in enumerate(group):
        left,right=axes[i]
        for ax in (left,right): ax.set_axis_off()
        if r is None:
            left.text(.5,.5,label+' · no qualifying exposure',ha='center',va='center')
            continue
        left.set_title(f"{label} · f{r['frame_id']} · {float(r['time_s']):.3f} s")
        left.imshow(png(vision,r))
        d=depth(vision,r); img=np.where((d>=.03)&(d<=2)&np.isfinite(d),d,np.nan)
        finite=img[np.isfinite(img)]
        if len(finite):
            lo,hi=np.percentile(finite,[5,95])
            lo=float(lo); hi=max(float(hi),lo+1e-6)
        else: lo,hi=.03,2.
        chart=right.imshow(img,cmap='viridis',vmin=lo,vmax=hi)
        fig.colorbar(chart,ax=right,fraction=.049,pad=.015,label='Depth (m)')
        heights.append(dict(label=label,exposure=r,display_range_m=[lo,hi]))
    return fig,heights

def masks(root,vision,records,summary):
    by={int(r['frame_id']):r for r in records}
    wanted=tuple(summary.get(k) for k in ('first_new_anchor_after_reentry','guard_accepted_anchor','qualified_m3_first'))
    chosen=[by[i] for i in dict.fromkeys(r['frame_id'] for r in wanted if r)]
    if not chosen:
        chosen=[records[-1]]
    fig,axes=plt.subplots(len(chosen),4,figsize=(12.5,3.3*len(chosen)+.4),constrained_layout=True,squeeze=False)
    fig.suptitle('Recovered detection reference and subsequent current masks (V1)',fontsize=13)
    for i,r in enumerate(chosen):
        pix=png(vision,r)
        layers=[rasters(root,vision,r,k) for k in ('m0','m3','truth')]
        for j,ax in enumerate(axes[i]):
            ax.set_axis_off()
            if j==0:
                ax.imshow(pix)
                label='Detector anchor' if r['accepted_detector_anchor']=='True' else 'Current exposure'
                ax.set_title(f"{label} · f{r['frame_id']} · {float(r['time_s']):.3f}s")
            else:
                name=('M0', 'M3', 'Independent visible truth')[j-1]
                overlay(ax,pix,layers[j-1],((.22,.51,.76,.43),(.98,.49,.12,.43),(.20,.78,.47,.37))[j-1],
                        'No visible pixels' if j==3 else 'No prediction')
                ax.set_title(name)
    return fig,chosen

def time_view(records,summary):
    run=[r for r in records if r['planned_section'] in ('initial_observe','transition','exit_fov',
                                                        'out_of_frame_hold','return_fov','reentry_observe')]
    t=[float(r['time_s']) for r in run]
    ratio=[num(r['fov_envelope_ratio']) for r in run]
    fig,axes=plt.subplots(3,1,figsize=(10.2,6.5),sharex=True,constrained_layout=True)
    fig.suptitle('Geometric field clipping, public visual availability and age')
    axes[0].plot(t,ratio,color='#286889',lw=1.4)
    axes[0].set_ylabel('In-frame envelope ratio')
    for n,(m,c) in enumerate((('v1','#4078ab'),('v2','#bf691f'))):
        y=[n+(.32 if r[m+'_available']=='True' else 0) for r in run]
        axes[1].step(t,y,where='post',color=c,label=m.upper())
    axes[1].set_yticks([0,.32,1,1.32],['V1 unavailable','V1 available','V2 unavailable','V2 available'])
    axes[2].plot(t,[num(r['last_anchor_age_s']) for r in run],color='#854879')
    axes[2].set_ylabel('Last anchor age (s)')
    axes[2].set_xlabel('Simulation time (s)')
    begin,end=summary.get('first_outside'),summary.get('last_outside')
    entry=summary.get('first_reentry')
    if begin and end:
        for ax in axes:
            ax.axvspan(begin['time_s'],end['time_s'],alpha=.15,color='#38435b')
            if entry: ax.axvline(entry['time_s'],ls='--',lw=.8,color='#2e9270')
    for ax in axes: ax.grid(alpha=.2)
    return fig,run

def recovery(records,summary):
    entry=summary.get('first_reentry')
    new=summary.get('guard_accepted_anchor') or summary.get('first_new_anchor_after_reentry')
    pick=[r for r in records if (entry and float(r['time_s'])>=entry['time_s']) and
          float(r['time_s'])<max(entry['time_s']+2,(new or entry)['time_s']+1)]
    fig,axes=plt.subplots(3,1,figsize=(10.2,7.1),sharex=True,constrained_layout=True)
    fig.suptitle('Post-entry mask quality and frozen gate outputs (V1)')
    if not pick:
        for ax in axes: ax.set_axis_off()
        axes[1].text(.5,.5,'No measured in-frame return in the sealed attempt',ha='center',va='center')
        return fig,pick
    t=[float(r['time_s']) for r in pick]
    axes[0].plot(t,[num(r['v1_m0_iou']) for r in pick],label='M0',color='#4078ab',marker='.',lw=1)
    axes[0].plot(t,[num(r['v1_m3_iou']) for r in pick],label='M3',color='#bf691f',marker='.',lw=1)
    axes[0].axhline(.50,ls=':',color='#38435b',label='Evaluation threshold')
    axes[0].set_ylabel('IoU')
    axes[1].plot(t,[num(r['v1_fp_px']) for r in pick],label='M3 FP',color='#aa3377',marker='.',lw=1)
    axes[1].plot(t,[num(r['v1_fn_px']) for r in pick],label='M3 FN',color='#5e3c99',marker='.',lw=1)
    axes[1].set_ylabel('Pixels')
    labels={'':0,'UNKNOWN':1,'UNCERTAIN':2,'REJECTED':3,'VALID':4}
    for gate,linestyle,color in (('q1','-','#4078ab'),('q2','--','#bf691f')):
        axes[2].step(t,[labels.get(r['v1_'+gate],0) for r in pick],label=gate.upper(),color=color,ls=linestyle,where='post')
    axes[2].set_yticks(list(labels.values()),['Missing','Unknown','Uncertain','Rejected','Valid'])
    axes[2].set_xlabel('Simulation time (s)')
    for ax in axes:
        if new: ax.axvline(new['time_s'],ls=':',lw=1.05,color='#2e9270')
        ax.legend(loc='lower right',frameon=False,ncol=3)
        ax.grid(alpha=.2)
    return fig,pick

def render(root,trial,dest):
    actual=root/'results/reappearance'
    common=[camera.ref(root,p) for p in (actual/'stages_by_exposure.csv',actual/'summary.json',
                root/'audit/online_trial_prediction_seal.json',root/'supervision/visibility_summary.json') if p.is_file()]
    result=[]
    posed=root/'audit/init/independent_camera_settled/camera_settled_receipt.json'
    if posed.is_file():
        result.append(camera.plot_geometry(root,posed,dest))
    if not (actual/'summary.json').exists():
        save(dest/'figure_manifest.json',dict(figure_count=len(result),scope=LABEL,figures=result,unavailable_online_measurements=True))
        return
    summary=read(actual/'summary.json')
    records=csv_rows(actual/'stages_by_exposure.csv')
    for code,fn in [('F06_actual_rgbd_sequence',lambda:sequence(root,trial/'vision',records,summary)),
                    ('F07_reentry_anchor_masks',lambda:masks(root,trial/'vision',records,summary)),
                    ('F08_full_out_quality_and_anchor_age',lambda:time_view(records,summary)),
                    ('F09_reentry_quality_timeline',lambda:recovery(records,summary)),
                    ('F04_actual_tactile_and_stop',lambda:synchronization(root,trial,groups(root)))]:
        fig,data=fn()
        result.append(camera.save_group(fig,dest,code,dict(numerical=data,source_receipts=common)))
    save(dest/'figure_manifest.json',dict(figure_count=len(result),scope=LABEL,figures=result,
      source_code=camera.ref(root,Path(__file__).resolve()),source_receipts=common,no_new_integrations_or_inference=True))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--rebuild',action='store_true')
    args=p.parse_args()
    root=args.root.resolve(strict=True); trial=root/'raw/contact_attempt_001'; dest=root/'figures'
    if not args.rebuild:
        render(root,trial,dest)
        return
    with tempfile.TemporaryDirectory(dir=root/'logs/tmp',prefix='reappear_figures_') as tmp:
        retry=Path(tmp)
        render(root,trial,retry)
        matching={}
        for f in sorted(p for p in retry.rglob('*') if p.is_file()):
            n=f.relative_to(retry).as_posix(); v=digest(f)
            require(v==digest(dest/n),'Figure rebuild hash mismatch: '+n)
            matching[n]=v
    save(root/'audit/m3_online_figure_rebuild.json',dict(status='PASS',matching_files=len(matching),files=matching))

if __name__=='__main__':
    main()
