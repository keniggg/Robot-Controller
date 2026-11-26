"""Build thesis figures, representative images, and video from admitted executed samples."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile

os.environ.setdefault('MPLBACKEND', 'Agg')
from matplotlib import pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, PngImagePlugin

SCOPE = 'simulation-derived | synchronous lockstep | continued source group'
COLORS = {'initial_observe':'#dcecf9', 'transition':'#f6ead3',
          'motion':'#dbeee4', 'terminal_hold':'#e6e4f5'}


def read(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def ref(root, path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return {'path':path.relative_to(root).as_posix(), 'sha256':h.hexdigest()}


def draw_phases(axes, t, trace):
    begin = 0
    for end in range(1, len(trace)+1):
        phase = trace[begin]['phase']
        if end < len(trace) and trace[end]['phase'] == phase:
            continue
        ti, tf = t[begin], t[min(end, len(t)-1)]
        for axis in axes:
            axis.axvspan(ti, tf, color=COLORS.get(phase, '#eee'), alpha=.8)
            axis.grid(alpha=.25)
        if tf > ti:
            a = axes[0]
            a.text((ti+tf)/2, 1.02, phase.replace('_',' '), ha='center',
                   transform=a.get_xaxis_transform(), fontsize=8)
        begin = end


def save_figure(root, manifest, figure_id, fig, columns, values, source_files, basis, caption):
    outputs = []
    for suffix, section in [('png','thesis_png'), ('pdf','thesis_pdf'), ('csv','numerical_sources')]:
        path = root/'figures'/section/(figure_id + '.' + suffix)
        path.parent.mkdir(parents=True, exist_ok=True)
        if suffix == 'csv':
            with path.open('x', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(columns)
                writer.writerows(values)
        else:
            fig.text(.02, -.02, SCOPE, fontsize=8)
            fig.savefig(path, dpi=220, bbox_inches='tight')
        outputs.append(ref(root, path))
    plt.close(fig)
    manifest.append(dict(figure_id=figure_id, outputs=outputs, data_sources=[ref(root,p) for p in source_files],
        script=ref(root, Path(__file__).resolve()), caption=caption, **basis))


def trace_figures(root, physical, manifest, identity):
    path = physical/'trajectory.jsonl'
    rows = jsonl(path)
    if len(rows) < 2:
        return
    t0 = rows[0]['simulation_time_s']
    time = np.array([r['simulation_time_s'] - t0 for r in rows])
    q = np.array([r['robot_qpos'] for r in rows])
    c = np.array([r['ctrl'] for r in rows])
    e = np.abs(q[:, :6] - c[:, :6]).max(axis=1)
    first_ref = physical/'first_actual_reference_write.json'
    mods = dict(identity, first_source_step=rows[0]['source_step'], last_source_step=rows[-1]['source_step'],
        first_simulation_time_s=t0, last_simulation_time_s=rows[-1]['simulation_time_s'],
        phase='executed physical trace', frame_id=None)
    stages = [r['phase'] for r in rows]
    step = [r['source_step'] for r in rows]
    applied = [r['applied_reference_index'] for r in rows]
    fig, axes = plt.subplots(3,1, figsize=(9,7), sharex=True, layout='constrained')
    draw_phases(axes, time, rows)
    for axis, idx in zip(axes[:2], (0, 2)):
        axis.plot(time, 1000*(c[:,idx]-c[0,idx]), label='Actual written reference', color='C0')
        axis.plot(time, 1000*(q[:,idx]-c[0,idx]), label='Actual feedback', color='C1', ls='--')
        axis.set_ylabel(f'J{idx+1} change (mrad)')
        axis.legend(fontsize=8, loc='best')
    axes[0].set_title('Reference handoff and joint feedback', pad=20)
    axes[0].scatter([0],[0],marker='x',color='black',s=42,zorder=5)
    axes[2].plot(time,1000*e,color='C0')
    axes[2].set(xlabel='Elapsed simulation time (s)',ylabel='Max arm error (mrad)')
    save_figure(root,manifest,'OBS-PILOT-02_reference_feedback',fig,
        ['source_step','sim_elapsed_s','phase','actual_written_reference_index','joint1_ctrl_rad','joint1_qpos_rad',
         'joint3_ctrl_rad','joint3_qpos_rad','arm_max_following_error_rad'],
        zip(step, time, stages, applied, c[:,0], q[:,0], c[:,2], q[:,2], e),
        [path]+([first_ref] if first_ref.exists() else []), mods,
        'Only executed intervals are plotted. The initial marker is the verified prior reference at the first write.')

    cam = np.array([r['camera_world_pos_m'] for r in rows])
    d = (cam-cam[0])*1000
    carton = np.asarray([r['position_displacement_m'] for r in rows])*1000
    force = [r['support_force_up_n'] for r in rows]
    supported = [r['active_support'] for r in rows]
    touching = [r['actual_robot_target_contact'] for r in rows]
    fig, axes = plt.subplots(3,1,figsize=(9,7),sharex=True,layout='constrained')
    draw_phases(axes,time,rows)
    for i,label in enumerate('XYZ'):
        axes[0].plot(time,d[:,i],label=label)
    axes[0].plot(time,np.linalg.norm(d,axis=1),label='Magnitude',c='black',ls=':')
    axes[0].set(ylabel='Wrist translation (mm)')
    axes[0].set_title('Actual camera motion and worktop support',pad=20)
    axes[0].legend(fontsize=8,ncols=4)
    axes[1].plot(time,force,label='Upward support',color='C2')
    axes[1].set_ylabel('Support force (N)')
    axes[1].legend(fontsize=8)
    axes[2].plot(time,carton,color='C2',label='Carton displacement')
    axes[2].set(xlabel='Elapsed simulation time (s)',ylabel='Carton displacement (mm)')
    axes[2].legend(fontsize=8)
    save_figure(root,manifest,'OBS-PILOT-02_camera_support',fig,
        ['source_step','sim_elapsed_s','phase','camera_dx_mm','camera_dy_mm','camera_dz_mm',
         'support_force_n','active_worktop_support','carton_displacement_mm','robot_carton_contact'],
        ((s,l,p,*xyz,f,a,g,contact) for s,l,p,xyz,f,a,g,contact in
         zip(step,time,stages,d,force,supported,carton,touching)),[path],mods,
        'Actual wrist translation is relative to the recovered source state. Support is from the worktop.')


def vision_figures(root, physical, manifest, identity):
    vision = physical/'vision'
    index = vision/'frames.jsonl'
    if not index.exists():
        return []
    frames = jsonl(index)
    if not frames:
        return []
    stamps = {'Publish':'published_ns','Receive':'received_ns','Consume start':'used_ns',
              'Result complete':'processing_completed_ns'}
    t = np.array([r['source_time_s'] for r in frames])
    local = t-t[0]
    values = {}
    for name,key in stamps.items():
        values[name] = np.array([(r[key]-r['capture_started_ns'])/1e6 if r.get(key) is not None else np.nan
                                 for r in frames])
    age = [1e3*(r['delivery_time_s']-r['source_time_s']) if r.get('delivery_time_s') is not None
           else np.nan for r in frames]
    base = dict(identity, first_source_step=frames[0]['source_step'], last_source_step=frames[-1]['source_step'],
        first_simulation_time_s=float(t[0]), last_simulation_time_s=float(t[-1]), phase='RUN',
        frame_id=[r['frame_id'] for r in frames], frame_uid=[r['frame_uid'] for r in frames])
    fig, axes = plt.subplots(2,1,figsize=(9,6),sharex=True,layout='constrained')
    for k,(label,curve) in enumerate(values.items()):
        axes[0].plot(local,curve,marker=['.','+','x','o'][k],label=label,lw=1)
    axes[0].set(title='Capture-start to recorded milestone',ylabel='Monotonic wall duration (ms)')
    axes[0].legend(ncols=2,fontsize=8)
    axes[1].scatter(local,age,label='Simulation age at delivery',s=15)
    axes[1].set(xlabel='Elapsed simulation time (s)',ylabel='Simulation age (ms)')
    axes[1].legend(fontsize=8)
    for axis in axes:
        axis.grid(alpha=.25)
    save_figure(root,manifest,'OBS-PILOT-02_wall_clock_delivery',fig,
        ['frame_uid','source_step','sim_time_s','phase','detector_status','simulation_age_ms']+[k+' (ms)' for k in stamps],
        ((r['frame_uid'],r['source_step'],r['source_time_s'],r['phase'],r['detection_status'],age[i],
          *(values[key][i] for key in stamps)) for i,r in enumerate(frames)),
        [index,vision/'events.jsonl'] if (vision/'events.jsonl').is_file() else [index],base,
        'Each marker refers to a formal exposure. Wall delay and simulation frame age use separate clocks.')
    if any(row['accepted_detector_anchor'] for row in frames):
        track_path=vision/'tracking_q1.jsonl'
        tracks=jsonl(track_path)
        fig,axis=plt.subplots(figsize=(9,4),layout='constrained')
        times={r['frame_id']:z for r,z in zip(frames,local)}
        for i,method in enumerate(('V1','V2'),1):
            for j,(state,mark) in enumerate((('VALID','o'),('UNCERTAIN','^'),('REJECTED','x'),('PENDING_REACQUIRE','s'))):
                xs=[times[r['frame_id']] for r in tracks if r['method']==method and r['q1_state']==state]
                if xs:
                    axis.scatter(xs,[i]*len(xs),marker=mark,c=f'C{j}',label=state if i==1 else None)
        xx=[z for r,z in zip(frames,local) if r['accepted_detector_anchor']]
        axis.scatter(xx,[3]*len(xx),c='black',marker='D',label='Qualified anchor')
        axis.set(yticks=[1,2,3],yticklabels=['V1','V2','YOLO anchor'],ylim=(.6,3.4),
                 xlabel='Elapsed simulation time (s)',title='Frozen algorithm observations and Q1 states')
        axis.legend(fontsize=8)
        save_figure(root,manifest,'OBS-PILOT-02_tracking_quality',fig,
            ['frame_uid','method','tracker_valid','q1_state'],
            ((r['frame_uid'],r['method'],r['tracker_valid'],r['q1_state']) for r in tracks),
            [index,track_path],base,'Q1 states come only from recorded consumers.')
    return frames


def annotated(root, physical, frames, identity):
    if not frames:
        return [], None
    vision=physical/'vision'
    out=root/'screenshots'
    out.mkdir(exist_ok=True)
    def pick(key,last=True):
        choices=[r for r in frames if r['phase']==key]
        return (choices[-1] if last else choices[0]) if choices else None
    rep=[('first',frames[0]),('transition',pick('transition')),('motion',pick('motion')),
         ('last_exposure',frames[-1]),('qualified_anchor',next((r for r in frames if r['accepted_detector_anchor']),None))]
    saved=[]
    for label,r in rep:
        if r is None or (saved and any(x['frame_uid']==r['frame_uid'] for x in saved)):
            continue
        original=vision/r['rgb_path']
        if ref(root,original)['sha256']!=r['rgb_sha256']:
            raise ValueError('Historical RGB hash mismatch')
        with Image.open(original) as pixels:
            rgb=pixels.convert('RGB')
        image=Image.new('RGB',(rgb.width,rgb.height+54),'#122234')
        image.paste(rgb,(0,0))
        labeler=ImageDraw.Draw(image)
        labeler.text((8,rgb.height+5),'simulation-derived original wrist exposure | ' + r['phase'],fill='white')
        labeler.text((8,rgb.height+20),r['run_id'],fill='white')
        labeler.text((8,rgb.height+35),'frame {} | source step {} | {:.9f} s | camera {}'.format(
            r['frame_id'],r['source_step'],r['source_time_s'],r['camera_numeric_id']),fill='white')
        f=out/f"{label}_{r['frame_id']:03d}.png"
        metadata=PngImagePlugin.PngInfo()
        for key in ('run_id','frame_uid','phase','source_step','source_time_s','camera_id','rgb_sha256'):
            metadata.add_text(key,str(r[key]))
        image.save(f,pnginfo=metadata)
        saved.append(dict(figure_id=f.stem,artifact=ref(root,f),data=ref(root,original),
            script=ref(root,Path(__file__).resolve()), caption='Display annotation from an actual recorded wrist exposure',
            **dict(identity,**{k:r[k] for k in ('run_id','frame_id','frame_uid','phase','source_step','source_time_s','camera_id')})))
    video=root/'videos'
    video.mkdir(exist_ok=True)
    output=video/'formal_wrist_exposures_lockstep.mp4'
    with tempfile.TemporaryDirectory(prefix='pilot02_video_frames_') as tmp:
        for i,r in enumerate(frames):
            f=vision/r['rgb_path']
            if ref(root,f)['sha256']!=r['rgb_sha256']:
                raise ValueError('Video input RGB hash mismatch')
            (Path(tmp)/f'{i:06d}.png').symlink_to(f)
        subprocess.run(['/usr/bin/ffmpeg','-nostdin','-v','error','-n','-threads','2','-framerate','15','-i',
            str(Path(tmp)/'%06d.png'),'-frames:v',str(len(frames)),'-vf',
            'pad=ceil(iw/2)*2:ceil(ih/2)*2,format=yuv420p','-an','-c:v','libx264',
            '-threads','2','-movflags','+faststart',str(output)],check=True)
    p=subprocess.run(['/usr/bin/ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames',
        '-of','json',str(output)],check=True,capture_output=True)
    if int(json.loads(p.stdout)['streams'][0]['nb_frames'])!=len(frames):
        raise ValueError('Encoded frames do not match actual exposures')
    info=dict(artifact=ref(root,output),script=ref(root,Path(__file__).resolve()),scope=SCOPE,
        source_frame_count=len(frames),display_hz=15,wall_rate_claim=False,
        ordered_frames=[{k:r[k] for k in ('run_id','frame_id','frame_uid','phase','source_step','source_time_s','rgb_path','rgb_sha256')} for r in frames])
    return saved, info


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--physical',type=Path,default=Path('raw/physical'))
    a=p.parse_args()
    root=a.root.resolve()
    physical=root/a.physical
    result=read(physical/'observation_result.json')
    identity={'run_id':result['run_id'],'source_group_id':result['source_group_id'],
        'model_sha256':result['model_sha256'],'source_snapshot_sha256':result['source_snapshot']['sha256']}
    manifest=[]
    trace_figures(root,physical,manifest,identity)
    frames=vision_figures(root,physical,manifest,identity)
    screenshots,video=annotated(root,physical,frames,identity)
    data=dict(figures=manifest,screenshots=screenshots,video=video,configurations=[
        ref(root,root/'configs/observation_pilot_policy.json'), ref(root,root/'configs/observation_vision.json')])
    with (root/'figure_manifest.json').open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    main()
