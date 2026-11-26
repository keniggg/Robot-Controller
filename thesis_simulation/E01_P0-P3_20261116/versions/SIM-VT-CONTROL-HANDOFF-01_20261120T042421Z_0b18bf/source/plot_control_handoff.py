"""Portable offline figures from one actual fixed-reference hold; no replay physics."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path

ROBOT_NAMES=tuple('Joint%d'%i for i in range(1,7))+('left_finger','right_finger')
KNOWN_MODEL='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
COLORS=('#405d8c','#c47424','#62a08a','#a04f5d','#8e6ba6','#46838f')


def need(ok,reason):
    if not ok:
        raise ValueError(reason)


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for v in iter(lambda:f.read(1024*1024),b''):h.update(v)
    return h.hexdigest()


def reference(p,root):
    p=p.resolve();root=root.resolve()
    rel=str(p.relative_to(root)) if p==root or root in p.parents else str(p)
    return dict(path=rel,sha256=sha(p),bytes=p.stat().st_size)


def vec(row,*keys):
    for name in keys:
        if name in row:
            v=row[name]
            v=list(v.values()) if isinstance(v,dict) else list(v)
            need(all(math.isfinite(float(x)) for x in v),'NONFINITE:'+name)
            return v
    raise KeyError(keys)


def time_of(row):
    for key in ('simulation_time_s','simulated_seconds','simulation_time'):
        if key in row:return float(row[key])
    raise KeyError('missing simulation time')


def robot_vec(row,name):
    if name=='qpos':
        return vec(row,'robot_qpos','robot_named_qpos','qpos')[:8]
    return vec(row,'robot_qvel','robot_named_qvel','qvel')[:8]


def arm_stationary(row):
    for key in ('whole_robot_stationary','whole_robot_stationary_sample','robot_stationary_sample','stationary_sample'):
        if key in row:
            x=row[key]
            if type(x) is bool:return x
            if isinstance(x,dict):
                for key2 in ('instantaneous','sample_pass','pass','instantaneous_pass'):
                    if type(x.get(key2)) is bool:return x[key2]
    return None


def streak(row):
    for name in ('stationary_streak','whole_robot_stationary_streak','stationary_streak_samples',
                 'stable_streak','window_samples'):
        if name in row:
            return int(row[name])
    return None


def paths(root,x):
    return x if x.is_absolute() else root/x


def extract(rows):
    start=rows[0]
    initial_q=robot_vec(start,'qpos')
    init_xyz=vec(start,'target_pos_m','carton_position_m')
    reference_ctrl=vec(start,'ctrl','actuator_position_reference')
    need(len(reference_ctrl)==8 and len(initial_q)==8 and len(init_xyz)==3,'WRONG_TRACE_SHAPE')
    times=[time_of(x) for x in rows]
    for i,(row,t) in enumerate(zip(rows,times)):
        need(row['step']==i and math.isfinite(t) and abs(t-times[0]-.002*i)<1e-11,'UNVERIFIED_TRACE_CLOCK')
        need(vec(row,'ctrl','actuator_position_reference')==reference_ctrl,'CTRL_CHANGED')
    arm=[];finger=[];support=[]
    for row,t in zip(rows,times):
        q=robot_vec(row,'qpos');v=robot_vec(row,'qvel')
        need(len(q)==len(v)==8,'WRONG_ROBOT_Q_SHAPE')
        common=dict(step=row['step'],source_step=row.get('source_step'),
                    simulation_time_s=t,elapsed_s=t-times[0],run_id=row.get('run_id'),
                    source_group_id=row.get('source_group_id'),model_sha256=row.get('model_sha256',KNOWN_MODEL))
        r=dict(common)
        for k,name in enumerate(ROBOT_NAMES[:6]):
            r.update({name+'_qpos_rad':q[k],name+'_qvel_rad_s':v[k],name+'_ctrl_rad':reference_ctrl[k],
                      name+'_drift_from_start_rad':q[k]-initial_q[k],name+'_tracking_error_rad':q[k]-reference_ctrl[k]})
        arm.append(r)
        r=dict(common)
        for k,name in enumerate(ROBOT_NAMES[6:],6):
            r.update({name+'_qpos_m':q[k],name+'_qvel_m_s':v[k],name+'_ctrl_m':reference_ctrl[k],
                      name+'_drift_from_start_m':q[k]-initial_q[k],name+'_tracking_error_m':q[k]-reference_ctrl[k]})
        r.update(actual_mimic_residual_m=q[6]+q[7],reference_mimic_residual_m=reference_ctrl[6]+reference_ctrl[7],
                 signed_coordinate_span_m=q[7]-q[6], cad_projection_gap_m=row.get('opening_m'))
        finger.append(r)
        xyz=vec(row,'target_pos_m','carton_position_m')
        dp=[a-b for a,b in zip(xyz,init_xyz)]
        target_speed=row.get('linear_speed_m_s')
        r=dict(common)
        r.update(target_world_x_m=xyz[0],target_world_y_m=xyz[1],target_world_z_m=xyz[2],
                 target_drift_x_m=dp[0],target_drift_y_m=dp[1],target_drift_z_m=dp[2],
                 target_drift_norm_m=math.sqrt(sum(x*x for x in dp)),target_linear_speed_m_s=target_speed,
                 target_angular_speed_rad_s=row.get('angular_speed_rad_s'),
                 support_force_up_n=row.get('support_force_up_n'),support_depth_m=row.get('support_penetration_m'),
                 geometric_bottom_overlap_m=row.get('geometric_bottom_overlap_m'),
                 active_support=row.get('active_support'),support_contacts=len(row.get('support_contacts') or []),
                 whole_robot_quiet_sample=row.get('stable_sample'),whole_robot_window_qualified=arm_stationary(row),
                 stationary_streak_samples=streak(row),stationary_window_s=row.get('stationary_window_s'),
                 low_arm_speed=row.get('low_arm_speed'),low_finger_speed=row.get('low_finger_speed'),
                 target_stationary_speed=row.get('target_stationary_speed'),
                 raw_step_guard=row.get('guard_failure') or row.get('stage_guard'))
        support.append(r)
    return arm,finger,support


def dump_csv(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)


def opts():
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    return plt


def path_for(out,kind,name):
    p=out/'figures'/kind/name
    p.parent.mkdir(parents=True,exist_ok=True)
    return p


def emit(plt,fig,out,stem):
    dest=[]
    for ext in ('png','pdf'):
        p=path_for(out,'thesis_'+ext,stem+'.'+ext)
        need(not p.exists(),'PLOT_EXISTS')
        fig.savefig(p,dpi=300,metadata={'CreationDate':None,'ModDate':None} if ext=='pdf' else {'Software':'Matplotlib'})
        dest.append(reference(p,out))
    plt.close(fig)
    return dest


def common(plt,n,title,footer):
    f,a=plt.subplots(n,1,figsize=(9,7.7),sharex=True)
    f.suptitle(title,fontsize=14,color='#182737')
    f.text(.5,.033,footer,ha='center',fontsize=8,color='#465261')
    f.subplots_adjust(left=.15,right=.94,bottom=.13,top=.90,hspace=.26)
    for p in a:
        p.grid(alpha=.25)
        p.spines['top'].set_visible(False)
        p.spines['right'].set_visible(False)
    a[-1].set_xlabel('Elapsed simulation time from the restored start (s)')
    return f,a


def marker(ax,series):
    ms=[x for x in series if x['step']==500]
    if ms:ax.axvline(ms[0]['elapsed_s'],color='#999999',lw=.8,ls=':',zorder=0)


def arm_plot(plt,d,footer):
    fig,a=common(plt,3,'Arm feedback during the fixed-reference hold',footer)
    time=[x['elapsed_s'] for x in d]
    for axis,(f,unit,fac) in zip(a,(('qvel_rad_s','Velocity (mrad/s)',1e3),
                 ('drift_from_start_rad','Drift (mrad)',1e3),('tracking_error_rad','q − ctrl (mrad)',1e3))):
        for j,n in enumerate(ROBOT_NAMES[:6]):
            axis.plot(time,[x[f'{n}_{f}']*fac for x in d],label=n,color=COLORS[j],lw=1.25)
        axis.set_ylabel(unit)
        marker(axis,d)
    a[0].legend(loc='upper right',ncol=3,frameon=False,fontsize=8)
    return fig


def finger_plot(plt,d,footer):
    fig,a=common(plt,3,'Independent finger feedback and unchanged references',footer)
    time=[x['elapsed_s'] for x in d]
    for j,label in enumerate(('left_finger','right_finger')):
        refval=d[0][label+'_ctrl_m']
        a[j].plot(time,[(x[label+'_qpos_m']-refval)*1e6 for x in d],lw=1.6,color=COLORS[j],label='Actual qpos')
        a[j].plot(time,[(x[label+'_ctrl_m']-refval)*1e6 for x in d],ls='--',color='#34363d',lw=1.1,label='Fixed ctrl')
        a[j].set_ylabel(f'{label.title().replace("_"," ")}\nq − ({refval*1000:+.3f} mm), µm')
        a[j].legend(frameon=False,fontsize=8,loc='best')
    a[2].plot(time,[x['actual_mimic_residual_m']*1e6 for x in d],color=COLORS[3],lw=1.6,label='Actual left + right')
    a[2].plot(time,[x['reference_mimic_residual_m']*1e6 for x in d],ls='--',color='#34363d',lw=1.1,label='Reference left + right')
    a[2].set_ylabel('Mimic residual (µm)')
    a[2].legend(frameon=False,fontsize=8,loc='best')
    for axis in a:marker(axis,d)
    return fig


def support_plot(plt,d,footer):
    fig,a=common(plt,3,'Carton support, drift and whole-robot quiet window',footer)
    time=[x['elapsed_s'] for x in d]
    if all(x['support_force_up_n'] is not None for x in d):
        a[0].plot(time,[x['support_force_up_n']*1000 for x in d],color=COLORS[2],lw=1.6,
                  label='Upward solved force')
    a[0].set_ylabel('Support force (mN)')
    for i,k in enumerate(('target_drift_norm_m','support_depth_m')):
        if all(x[k] is not None for x in d):
            a[1].plot(time,[x[k]*1000 for x in d],color=COLORS[i],lw=1.5,
                      label=('Carton displacement' if i==0 else 'Contact depth'))
    a[1].set_ylabel('Length (mm)')
    a[1].legend(frameon=False,fontsize=8,loc='best')
    if all(x['whole_robot_quiet_sample'] is not None for x in d):
        a[2].step(time,[float(bool(x['whole_robot_quiet_sample'])) for x in d],where='post',
                  color=COLORS[3],lw=1.4,label='Quiet sample')
    else:
        a[2].text(.03,.35,'No whole-robot sample flags in sealed rows',transform=a[2].transAxes,
                  fontsize=9,color='#465261')
    qual=[x for x in d if x['whole_robot_window_qualified'] is True]
    if qual:
        a[2].scatter([x['elapsed_s'] for x in qual],[.90 for x in qual],color='#37313a',marker='D',s=24,
                     label='Qualified 0.200 s window',zorder=4)
    if all(x['active_support'] is not None for x in d):
        a[2].step(time,[.12+float(bool(x['active_support'])) for x in d],where='post',
                  color=COLORS[2],ls='--',lw=1.1,label='Active support (+0.12 for display)')
    if any(x['stationary_streak_samples'] is not None for x in d):
        twin=a[2].twinx()
        twin.step(time,[(x['stationary_streak_samples'] if x['stationary_streak_samples'] is not None else float('nan')) for x in d],
                  where='post',color='#698099',alpha=.65,lw=1,label='Quiet samples')
        twin.set_ylabel('Streak (samples)',color='#617591')
        twin.spines['top'].set_visible(False)
    a[2].set_ylim(-.08,1.32)
    a[2].set_yticks([0,1],('fail','pass'))
    a[2].set_ylabel('Sample gate')
    if a[2].get_legend_handles_labels()[0]:a[2].legend(frameon=False,fontsize=8,loc='best')
    for axis in a:marker(axis,d)
    return fig


def main(a):
    root=a.root.resolve();out=a.output.resolve()
    trace=paths(root,a.trajectory);result=paths(root,a.result)
    rows=[json.loads(z) for z in trace.read_bytes().splitlines()]
    r=json.loads(result.read_bytes())
    need(len(rows)>1 and len(rows)<=1001,'NO_ACTUAL_NEW_HOLD_OR_OVERSIZED')
    if 'new_mj_steps' in r:
        need(r['new_mj_steps']==len(rows)-1==rows[-1]['step'],'RESULT_ACTUAL_STEP_MISMATCH')
        need(r['run_id']==rows[0]['run_id'] and r['ctrl_values_changed']==0 and
             r['trajectory']['sha256']==sha(trace),'RESULT_RUN_CTRL_OR_TRACE_MISMATCH')
    need(rows[0].get('run_id') and len({x.get('run_id') for x in rows})==1,'MULTIPLE_RUNS_IN_ONE_TRACE')
    need(all(x.get('model_sha256',r.get('model_sha256',KNOWN_MODEL))==KNOWN_MODEL for x in rows),
         'MODEL_IDENTITY')
    arm,finger,support=extract(rows)
    available={"start":rows[0],"end":rows[-1]}
    if len(rows)>500:
        available["mid_500"]=rows[500]
    snapshots=[]
    for name, row in available.items():
        snap=trace.parent/f'{name}_snapshot.json'
        if snap.is_file():
            s=json.loads(snap.read_bytes())
            need(s['model_sha256']==KNOWN_MODEL and float(s.get('simulation_time_s',s.get('simulated_seconds')))==time_of(row)
                 and int(s.get('step',s.get('source_step')))==row['step'],'PLOT_SNAPSHOT_SOURCE_MISMATCH')
            snapshots.append(dict(phase=name,step=row['step'],simulation_time=time_of(row),**reference(snap,root)))
    cfg=paths(root,a.config) if a.config else None
    cfg_ref=reference(cfg,root) if cfg else None
    plt=opts()
    footer=('Simulation-derived • %s • hold steps %d–%d\n'
            'Frozen source state; qpos allowed to evolve under original references.')%(
                rows[0]['run_id'],rows[0]['step'],rows[-1]['step'])
    groups=[('arm_feedback',arm,arm_plot),('finger_feedback',finger,finger_plot),
            ('carton_support_and_stationarity',support,support_plot)]
    evidence=[]
    for suffix,series,draw in groups:
        stem='CONTROL-HANDOFF-01_'+suffix
        num=path_for(out,'numerical_sources',stem+'.csv')
        dump_csv(num,series)
        evidence.append(dict(figure_id=stem,source_scope='single physical continuation; simulation-derived',
            source_group_id=rows[0].get('source_group_id'), run_id=rows[0]['run_id'],
            step_start=rows[0]['step'],step_end=rows[-1]['step'],
            simulation_time_start_s=time_of(rows[0]),simulation_time_end_s=time_of(rows[-1]),
            source_model_sha256=KNOWN_MODEL,source=[reference(trace,root),reference(result,root)],
            config=cfg_ref, snapshots=snapshots,
            numeric_sources=[reference(num,out)],generator=reference(Path(__file__),root),
            outputs=emit(plt,draw(plt,series,footer),out,stem)))
    here=out/'audit'
    here.mkdir(parents=True,exist_ok=True)
    with (here/'hold_figure_manifest.json').open('x',encoding='utf-8') as f:
        json.dump(evidence,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trajectory',type=Path,required=True)
    p.add_argument('--result',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--config',type=Path)
    main(p.parse_args())
