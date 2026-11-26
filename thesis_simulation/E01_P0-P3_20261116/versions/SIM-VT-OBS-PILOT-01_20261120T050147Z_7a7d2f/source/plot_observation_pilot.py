"""Plot archived, sampled observation data only; each panel has a numerical CSV."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import os

os.environ.setdefault('MPLBACKEND','Agg')
from matplotlib import pyplot as plt
import numpy as np

SCOPE='simulation-derived | development pilot | single continued source group'


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_bytes())


def rows(p):
    return [json.loads(line) for line in p.read_bytes().splitlines() if line.strip()]


def num(seq,key,n=1):
    return np.asarray([row.get(key, np.nan if n==1 else [np.nan]*n) for row in seq],float)


def csv_rows(p, fields, data):
    with p.open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def phases(ax, t, phase):
    fixed={'preobserve':'#cfe3fa','initial_observe':'#cfe3fa','observation_start':'#cfe3fa',
           'transition':'#f8dbb9','motion':'#d0e6d5','observation_move':'#d0e6d5','terminal_hold':'#dfe4f5','hold':'#dfe4f5'}
    runs=[]
    start=0
    for i,z in enumerate(phase[1:],1):
        if z==phase[start]:
            continue
        runs.append((start,i,phase[start]))
        start=i
    runs.append((start,len(phase)-1,phase[start]))
    for a,b,z in runs:
        ax.axvspan(t[a],t[b],color=fixed.get(z,'#ebeef1'),alpha=.46,zorder=0)
        if t[b]>t[a] and ax.get_subplotspec().is_first_row():
            ax.text((t[a]+t[b])/2,1.02,z.replace('_',' '),transform=ax.get_xaxis_transform(),ha='center',fontsize=8)


def publish(root, out, table, source_set, config_set, stem, fig, fields, data, run_id, step_min, step_max):
    refs={}
    for group,suffix in [('thesis_png','png'),('thesis_pdf','pdf'),('numerical_sources','csv')]:
        path=out/'figures'/group/f'{stem}.{suffix}'
        path.parent.mkdir(parents=True,exist_ok=True)
        if suffix=='csv':
            csv_rows(path,fields,data)
        else:
            fig.savefig(path,dpi=240 if suffix=='png' else None,bbox_inches='tight')
        refs[suffix]=dict(path=path.relative_to(out).as_posix(),sha256=sha(path))
    def link(p):
        p=p.resolve()
        return dict(path=p.relative_to(root).as_posix(),sha256=sha(p))
    table.append(dict(figure_id=stem,outputs=refs,source=[link(p) for p in source_set],
        configs=[link(p) for p in config_set],generator=link(Path(__file__)),
        run_id=run_id,source_step_min=int(step_min),source_step_max=int(step_max),scope=SCOPE))
    plt.close(fig)


def static_plan(root,out,table,start,schedule,trace,reference):
    "Show the verified plan and the only actual boundary without inventing a trace."
    fk_path=root/'plans/reference_camera_fk.json'
    fk=read(fk_path)['samples']
    t=np.array([s['elapsed_simulation_s'] for s in schedule])
    phase=[s['phase'] for s in schedule]
    step0=start['source_step']
    base=np.asarray(start['camera_world_pos_m'])
    camera=(np.array([sample['camera_world_pos_m'] for sample in fk])-base)*1000
    q=np.asarray([s['arm_position_rad'] for s in schedule])
    old=np.asarray(start['ctrl'][:6])
    actual=np.asarray(start['robot_qpos'][:6])
    cfg=[root/'configs/observation_pilot_policy.json']
    fig,axs=plt.subplots(2,1,figsize=(9,6),layout='constrained',sharex=True)
    for ax in axs:
        phases(ax,t,phase);ax.grid(alpha=.25)
    for i,key in enumerate('XYZ'):
        axs[0].plot(t,camera[:,i],ls='--',label=f'Planned {key}')
    axs[0].scatter([0],[0],marker='x',c='black',s=65,label='Only recorded actual boundary',zorder=4)
    axs[0].set_ylabel('Position relative to actual start (mm)')
    axs[0].set_title('Planned camera position from static FK',pad=20)
    axs[0].legend(ncol=2,loc='best')
    axs[1].plot(t,np.linalg.norm(camera,axis=1),ls='--',label='Planned translation')
    axs[1].scatter([0],[0],marker='x',c='black',s=65,zorder=4,label='Actual source-step 228')
    axs[1].set(xlabel='Planned elapsed simulation time (s)',ylabel='Translation magnitude (mm)')
    axs[1].legend(loc='best')
    fig.suptitle('Admitted observation plan | physical steps = 0')
    fig.text(.01,-.02,SCOPE,fontsize=8)
    publish(root,out,table,[trace,reference,fk_path],cfg,'OBS-PILOT-01_camera_plan_only',fig,
        ['planned_step','elapsed_s','phase','plan_dx_mm','plan_dy_mm','plan_dz_mm','has_actual_boundary'],
        ((i,float(z),q1,*d,int(i==0)) for i,(z,q1,d) in enumerate(zip(t,phase,camera))),
        start['run_id'],step0,step0)
    fig,ax=plt.subplots(figsize=(9,5),layout='constrained')
    phases(ax,t,phase);ax.grid(alpha=.25)
    for i in range(6):
        ax.plot(t,(q[:,i]-old[i])*1000,c=f'C{i}',ls='--',label=f'Planned J{i+1}')
        ax.scatter([0],[(actual[i]-old[i])*1000],marker='x',s=45,c=f'C{i}',zorder=4)
    ax.set(xlabel='Planned elapsed simulation time (s)',ylabel='Deviation from old reference (mrad)')
    ax.set_title('Reference continuity | crosses are observed start, zero new writes',pad=20)
    ax.legend(ncol=3,loc='best')
    fig.text(.01,-.02,SCOPE,fontsize=8)
    publish(root,out,table,[trace,reference],cfg,'OBS-PILOT-01_reference_plan_only',fig,
        ['planned_step','elapsed_s','phase']+[f'plan_j{i}_rad' for i in range(1,7)]+[f'actual_j{i}_rad' for i in range(1,7)],
        ((i,float(z),region,*planned,*(actual if i==0 else ['']*6))
            for i,(z,region,planned) in enumerate(zip(t,phase,q))),
        start['run_id'],step0,step0)


def motion(root,out,table,trace,reference):
    seq=rows(trace)
    native=read(reference)
    schedule=native['samples'] if 'samples' in native else native['rows']
    if len(schedule)<len(seq):
        raise ValueError('Executed states exceed frozen reference schedule')
    s=seq[0]
    if len(seq)==1:
        static_plan(root,out,table,seq[0],schedule,trace,reference)
        return
    t=num(seq,'simulation_time_s')-s['simulation_time_s']
    step=num(seq,'source_step')
    camera=num(seq,'camera_world_pos_m',3)
    q=num(seq,'robot_qpos',8)
    ctrl=num(seq,'ctrl',8)
    phase=[x.get('phase',x.get('stage','unknown')) for x in seq]
    observed_disp=(camera-camera[0])*1000
    fk_path=root/'plans/reference_camera_fk.json'
    fk=read(fk_path)['samples']
    if len(fk)!=len(schedule):
        raise ValueError('Reference FK samples do not match the admitted schedule')
    plan_cam=np.asarray([x['camera_world_pos_m'] for x in fk[:len(seq)]],float)
    plan_disp=(plan_cam-camera[0])*1000
    rid=s['run_id']
    configs=[root/'configs/observation_pilot_policy.json']
    fig,axs=plt.subplots(2,1,figsize=(9,6),layout='constrained',sharex=True)
    for ax in axs:
        ax.grid(alpha=.28);phases(ax,t,phase)
    for i,key in enumerate('XYZ'):
        axs[0].plot(t,observed_disp[:,i],label=f'Measured {key}')
    axs[0].set(ylabel='Measured displacement (mm)',title='Wrist camera translation from actual start')
    axs[0].legend(ncol=3,loc='best')
    if np.isfinite(plan_disp).all():
        axs[1].plot(t,np.linalg.norm(plan_disp,axis=1),label='FK of reference, relative to actual start')
    axs[1].plot(t,np.linalg.norm(observed_disp,axis=1),label='Actual state')
    axs[1].set(xlabel='Elapsed simulation time (s)',ylabel='Translation magnitude (mm)')
    axs[1].legend(loc='best')
    fig.suptitle('Observation path in world coordinates',fontsize=15)
    fig.text(.01,-.02,SCOPE,fontsize=8)
    publish(root,out,table,[trace,reference,fk_path],configs,'OBS-PILOT-01_camera_motion',fig,
        ['source_step','elapsed_s','phase','actual_dx_mm','actual_dy_mm','actual_dz_mm','plan_dx_mm','plan_dy_mm','plan_dz_mm'],
        ((int(k),time,z,*a,*b) for k,time,z,a,b in zip(step,t,phase,observed_disp,plan_disp)),rid,step[0],step[-1])

    fig,axs=plt.subplots(2,1,figsize=(9,6),layout='constrained',sharex=True)
    for ax in axs:
        ax.grid(alpha=.28);phases(ax,t,phase)
    for i in range(6):
        c=f'C{i}'
        axs[0].plot(t,(ctrl[:,i]-ctrl[0,i])*1000,c=c,label=f'J{i+1}')
        axs[0].plot(t,(q[:,i]-ctrl[0,i])*1000,c=c,alpha=.75,ls='--')
    axs[0].set(ylabel='Relative to old reference (mrad)',title='Solid reference / dashed actual position')
    axs[0].legend(ncol=6,loc='best')
    axs[1].plot(t,np.max(abs(q[:,:6]-ctrl[:,:6]),axis=1)*1000,c='C0',label='Maximum arm error')
    axs[1].set(xlabel='Elapsed simulation time (s)',ylabel='Absolute following error (mrad)')
    axs[1].legend(loc='best')
    fig.suptitle('Reference handoff and joint feedback',fontsize=15)
    fig.text(.01,-.02,SCOPE,fontsize=8)
    fields=['source_step','elapsed_s','phase']+[f'actual_j{i}_rad' for i in range(1,7)]+[f'ctrl_j{i}_rad' for i in range(1,7)]
    publish(root,out,table,[trace,reference],configs,'OBS-PILOT-01_reference_handoff',fig,fields,
        ((int(k),time,z,*a[:6],*b[:6]) for k,time,z,a,b in zip(step,t,phase,q,ctrl)),rid,step[0],step[-1])


def vision(root,out,table,frame_log,track_log):
    frames=rows(frame_log)
    if not frames:
        return
    tracks=rows(track_log) if track_log.is_file() else []
    reference_time=frames[0]['source_time_s']
    elapsed=np.array([x['source_time_s']-reference_time for x in frames])
    used=np.array([x.get('used_ns') is not None for x in frames])
    detected=np.array([bool(x.get('accepted_detector_anchor')) for x in frames])
    invoked=np.array([x.get('inference_started_ns') is not None for x in frames])
    identifiers=[x['frame_id'] for x in frames]
    order={name:i for i,name in enumerate(identifiers)}
    states={name:{} for name in identifiers}
    for track in tracks:
        if track['frame_id'] in states:
            states[track['frame_id']][track.get('method',track.get('algorithm','tracker'))]=track
    def category(row):
        if not row:
            return ''
        for k in ('q1_state','Q1','q1','quality_state','status'):
            val=row.get(k)
            if isinstance(val,dict):
                val=val.get('state',val.get('status'))
            if isinstance(val,str):
                return val
        return ''
    fig,ax=plt.subplots(figsize=(9,4.5),layout='constrained')
    ax.scatter(elapsed,np.ones(len(frames)),s=16,label='Original RGB-D exposure',c='C0')
    if used.any():
        ax.scatter(elapsed[used],np.full(used.sum(),2),s=16,label='Consumed',c='C2')
    if invoked.any():
        ax.scatter(elapsed[invoked],np.full(invoked.sum(),3),s=18,label='Frozen YOLO call',c='C1')
    if detected.any():
        ax.scatter(elapsed[detected],np.full(detected.sum(),4),s=24,label='Qualified YOLO anchor',c='C3',marker='D')
    methods=sorted({k for by_method in states.values() for k in by_method})
    yt=[1,2,3,4];labels=['RGB-D','Consumer','YOLO call','Qualified anchor']
    symbols={'VALID':('C2','o'),'UNCERTAIN':('C1','^'),'REJECTED':('C3','x'),
             'PENDING_REACQUIRE':('C4','s')}
    for y,method in enumerate(methods,5):
        yt.append(y);labels.append(method+' / Q1')
        for label in sorted({category(s.get(method)) for s in states.values()}):
            if not label:
                continue
            xs=[elapsed[order[k]] for k,v in states.items() if category(v.get(method))==label]
            col,symbol=symbols.get(label,('C7','_'))
            ax.scatter(xs,[y]*len(xs),s=18,c=col,marker=symbol,
                       label=label if y==5 else None)
    ax.set(yticks=yt,yticklabels=labels,xlabel='Elapsed simulation time (s)',ylim=(.4,max(yt)+.7),
           title='Causal vision events at actual exposures')
    ax.grid(axis='x',alpha=.4)
    ax.legend(loc='upper right',fontsize=8,ncol=2)
    fig.text(.01,-.02,SCOPE,fontsize=8)
    cfg=[root/'configs/observation_vision.json']
    sources=[frame_log]+([track_log] if track_log.is_file() else [])
    first,last=frames[0],frames[-1]
    publish(root,out,table,sources,cfg,'OBS-PILOT-01_visual_events',fig,
        ['frame_id','source_step','elapsed_s','used','yolo_invoked','anchor']+[m+'_q1' for m in methods],
        ((k,x['source_step'],float(t),int(u),int(i),int(d),*[category(states[k].get(m)) for m in methods])
            for x,k,t,u,i,d in zip(frames,identifiers,elapsed,used,invoked,detected)),
        first['run_id'],first['source_step'],last['source_step'])

    metrics={'Capture':('capture_started_ns','capture_complete_ns'),
          'Inference':('inference_started_ns','inference_complete_ns'),
          'Published to received':('published_ns','received_ns'),
          'Exposure to consumed':('capture_started_ns','used_ns')}
    def diff(row,a,b):
        x,y=row.get(a),row.get(b)
        return (y-x)*1e-6 if x is not None and y is not None else np.nan
    sequences={name:np.array([diff(x,*keys) for x in frames]) for name,keys in metrics.items()}
    age=np.array([(x['delivery_time_s']-x['source_time_s'])*1000
                  if x.get('delivery_time_s') is not None else np.nan for x in frames])
    fig,axs=plt.subplots(2,1,figsize=(9,6),layout='constrained',sharex=True)
    for ax in axs:
        ax.grid(alpha=.24)
    for name,samples in sequences.items():
        if np.isfinite(samples).any():
            axs[0].plot(elapsed,samples,marker='.',ms=4,label=name)
    axs[0].set(yscale='symlog',ylabel='Host monotonic duration (ms)',title='Measured software time')
    axs[0].legend(ncol=2,fontsize=8)
    axs[1].plot(elapsed,age,label='Delivery state minus exposure state',c='C2')
    axs[1].set(xlabel='Elapsed simulation time (s)',ylabel='Simulation age at delivery (ms)',
               title='Simulation time during lockstep processing')
    axs[1].legend(loc='best',fontsize=8)
    fig.text(.01,-.02,SCOPE,fontsize=8)
    publish(root,out,table,sources,cfg,'OBS-PILOT-01_delivery_latency',fig,
        ['frame_id','source_step','elapsed_s','simulation_age_ms']+[k+'_ms' for k in metrics],
        ((k,x['source_step'],float(t),float(z),*[float(sequences[name][i]) for name in metrics])
            for i,(k,x,t,z) in enumerate(zip(identifiers,frames,elapsed,age))),
        first['run_id'],first['source_step'],last['source_step'])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--trace',type=Path,default=Path('raw/physical/trajectory.jsonl'))
    p.add_argument('--reference',type=Path,default=Path('plans/reference_trajectory.json'))
    args=p.parse_args()
    root=args.root.resolve()
    outs=[]
    motion(root,args.out.resolve(),outs,root/args.trace,root/args.reference)
    frame_log=root/'raw/physical/vision/frames.jsonl'
    if frame_log.is_file():
        vision(root,args.out.resolve(),outs,frame_log,root/'raw/physical/vision/tracking_q1.jsonl')
    image_manifest=args.out/'figures/plot_manifest.json'
    with image_manifest.open('x',encoding='utf-8') as stream:
        stream.write(json.dumps(outs,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    main()
