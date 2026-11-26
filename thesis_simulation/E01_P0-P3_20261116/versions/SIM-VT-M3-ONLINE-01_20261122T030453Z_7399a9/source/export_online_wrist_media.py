"""Export stills and nominal 15 Hz playback from sealed actual wrist exposures."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess

from verify_online_physics import read,rows,require,save,sha


def export(root,trial):
    raw=trial/'vision'
    index=raw/'frames.jsonl'
    seal=read(root/'audit/online_trial_prediction_seal.json')
    proof=seal['identity']
    require(proof[index.relative_to(root).as_posix()]['sha256']==sha(index),'Unsealed online frame log')
    exposures=[r for r in rows(index) if r['formal_run_exposure'] and r['consumer_completed']]
    require(exposures,'No actual formal exposures')
    first_file=trial/'first_active_pad_contact.json'
    stop_file=trial/'decisions/stop_summary.json'
    contact=read(first_file) if first_file.is_file() else None
    stop=read(stop_file) if stop_file.is_file() else {}
    ordered=[('initial',exposures[0])]
    if contact:
        before=[r for r in exposures if r['source_step']<contact['source_step']]
        after=[r for r in exposures if r['source_step']>=contact['source_step']]
        if before:
            ordered.append(('before_contact',before[-1]))
        if after:
            ordered.append(('contact',after[0]))
    else:
        before=exposures[:-1]
        after=exposures[-1:]
    stop_step=stop.get('confirmed_stop_source_step')
    af=[r for r in exposures if stop_step is not None and r['source_step']>=stop_step]
    if af:
        ordered.append(('after_confirmed_stop',af[0]))
    ordered.append(('final',exposures[-1]))
    seen=set()
    saved=[]
    for label,r in ordered:
        fid=r['frame_id']
        if fid in seen:
            continue
        seen.add(fid)
        source=raw/r['rgb_path']
        require(proof[source.relative_to(root).as_posix()]['sha256']==sha(source)==r['rgb_sha256'],
                'Media input hash mismatch')
        dest=root/'screenshots'/f'{label}_{fid:06d}.png'
        with source.open('rb') as a,dest.open('xb') as b:
            shutil.copyfileobj(a,b)
        saved.append(dict(kind=label,frame_id=fid,frame_uid=r['frame_uid'],source_step=r['source_step'],
            simulation_time_s=r['source_time_s'],raw_path=source.relative_to(root).as_posix(),
            destination=dest.relative_to(root).as_posix(),sha256=sha(dest)))
    video_rows=before[-25:]+after[:60] if contact else exposures[-30:]
    frames=[r['frame_id'] for r in video_rows]
    video_info=None
    ffmpeg=shutil.which('ffmpeg')
    if ffmpeg and len(frames)>=2 and frames==list(range(frames[0],frames[-1]+1)):
        for r in video_rows:
            source=raw/r['rgb_path']
            require(source==raw/'raw_rgb'/f"{r['frame_id']:06d}.png" and sha(source)==r['rgb_sha256'],
                    'Video archive frame mismatch')
        video=root/'videos/online_wrist_contact_nominal_15hz.mp4'
        command=[ffmpeg,'-nostdin','-loglevel','error','-n','-framerate','15','-start_number',str(frames[0]),
                 '-i',str(raw/'raw_rgb/%06d.png'),'-frames:v',str(len(frames)),'-vf','pad=ceil(iw/2)*2:ceil(ih/2)*2',
                 '-c:v','libx264','-threads','2','-pix_fmt','yuv420p','-metadata',
                 'comment=simulation-derived; online-in-loop MuJoCo; nominal exposure playback',str(video)]
        result=subprocess.run(command,cwd=root,capture_output=True)
        if result.returncode==0:
            video_info=dict(path=video.relative_to(root).as_posix(),sha256=sha(video),recorded_source_frames=[
                  {k:r[k] for k in ('frame_id','frame_uid','source_step','source_time_s','rgb_path','rgb_sha256')} for r in video_rows],
                  playback_nominal_hz=15,scope='actual wrist RGB exposures compiled offline at nominal simulation sampling cadence')
        else:
            (root/'logs/video_export_stderr.log').write_bytes(result.stderr)
    data=dict(status='PASS',scope='simulation-derived online-in-loop archived wrist exposures',screenshots=saved,video=video_info,
      source_index_sha256=sha(index),new_render_or_mujoco_steps=0)
    save(root/'results/wrist_media_manifest.json',data)
    return data


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    a=p.parse_args()
    d=export(a.root.resolve(strict=True),a.trial.resolve(strict=True))
    print(d['status'],len(d['screenshots']),bool(d['video']))
