"""Independent, portable readback of sealed physical and acquisition evidence."""
import argparse
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
import struct


def check(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def binary(values):
    return struct.pack('<{}d'.format(len(values)),*values)


def relative_portable(root, scope, item):
    rel=PurePosixPath(str(item).replace('\\','/'))
    if rel.is_absolute():
        if root.name in rel.parts:
            rel=PurePosixPath(*rel.parts[rel.parts.index(root.name)+1:])
        else:
            raise ValueError('Archived file is unrelated to version: '+str(item))
        scope=root
    check('..' not in rel.parts,'Nonlocal artifact '+str(item))
    for directory in (scope,root):
        p=directory.joinpath(*rel.parts)
        if p.is_file():
            check(root in p.resolve().parents,'File outside archive')
            return p
    raise FileNotFoundError(str(item))


def stat(seq):
    if not seq:
        return None
    x=sorted(seq)
    middle=len(x)//2
    med=(x[middle-1]+x[middle])/2 if len(x)%2==0 else x[middle]
    return dict(count=len(x),minimum=x[0],median=med,p95=x[math.ceil(.95*len(x))-1],maximum=x[-1])


def audit(root):
    raw=root/'raw/physical'
    st=read(root/'evidence/observed_start.json')
    outcome=read(raw/'observation_result.json')
    schedule=read(root/'plans/reference_trajectory.json')
    expected=schedule.get('samples',schedule.get('rows'))
    rows=jsonl(raw/'trajectory.jsonl')
    check(rows and isinstance(expected,list) and len(rows)<=len(expected),'Invalid physical/reference table length')
    old=binary(st['ctrl'])
    state=read(raw/'start_snapshot.json')
    check(binary(state['state'])==binary(st['state']),'Restored full integration state changed')
    check(binary(rows[0]['ctrl'])==old and binary(rows[0]['qvel'])==binary(st['qvel']),'Source ctrl or qvel changed')
    log_by_step={}
    for i,row in enumerate(rows):
        step=row['source_step']
        t=row['simulation_time_s']
        check(step==st['source_step']+i and abs(t-st['simulation_time_s']-.002*i)<1e-11,'Noncontiguous clock')
        check(binary(row['ctrl'][-2:])==binary(st['ctrl'][-2:]),'Finger reference modified')
        check(row['run_id']==rows[0]['run_id'],'Mixed runs')
        owner=row['applied_reference_index']
        check(owner==max(i-1,0),'Reference writer step does not map to frozen boundary')
        command=expected[owner]['arm_position_rad']
        check(binary(row['ctrl'][:6])==binary(command),'Applied arm reference differs from admitted bytes')
        check(row['actual_robot_target_contact'] is False or row['guard_failure'],
              'Robot contact failed to trigger a pilot stop')
        if i:
            check(row['monotonic_ns']>=rows[i-1]['monotonic_ns'],'Nonmonotonic step wall time')
        log_by_step[step]=row
    end_path=raw/('end_snapshot.json' if (raw/'end_snapshot.json').exists() else 'stopped_snapshot.json')
    if end_path.exists():
        end=read(end_path)
        check(end['source_step']==rows[-1]['source_step'] and end['simulation_time_s']==rows[-1]['simulation_time_s'],
              'End state does not bind to last row')
        for channel in ('qpos','qvel','ctrl'):
            check(binary(end[channel])==binary(rows[-1][channel]),channel+' differs from terminal row')
    frames_path=raw/'vision/frames.jsonl'
    frames=jsonl(frames_path) if frames_path.exists() else []
    latency={'capture':[],'queue':[],'inference':[],'publish_to_receive':[],'receive_to_use':[],'capture_to_use':[]}
    frame_ids=set()
    anchor_count=0
    for frame in frames:
        fid=frame['frame_id'];step=frame['source_step'];t=frame['source_time_s']
        check(fid not in frame_ids and frame['run_id']==rows[0]['run_id'],'Duplicated or foreign frame')
        frame_ids.add(fid)
        check(step in log_by_step and math.isclose(log_by_step[step]['simulation_time_s'],t,rel_tol=0,abs_tol=1e-12),
              'Exposure cannot be joined to captured physical state')
        check(frame['source_step']<=frame['delivery_step'] and t<=frame['delivery_time_s'],'Noncausal delivery')
        for key in ('rgb','depth','support','capture_state'):
            file=relative_portable(root,raw/'vision',frame[key+'_path'])
            check(sha(file)==frame[key+'_sha256'],key+' does not match archived original')
        anchor_count+=bool(frame.get('accepted_detector_anchor'))
        wall_fields=('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
                     'inference_complete_ns','published_ns','received_ns','used_ns')
        known=[frame[k] for k in wall_fields if frame.get(k) is not None]
        check(known==sorted(known),'Reversed monotonic capture/use timestamp')
        for metric,(a,b) in {'capture':('capture_started_ns','capture_complete_ns'),
            'queue':('enqueue_ns','inference_started_ns'),'inference':('inference_started_ns','inference_complete_ns'),
            'publish_to_receive':('published_ns','received_ns'),'receive_to_use':('received_ns','used_ns'),
            'capture_to_use':('capture_started_ns','used_ns')}.items():
            if frame.get(a) is not None and frame.get(b) is not None:
                latency[metric].append((frame[b]-frame[a])*1e-6)
    tracked_path=raw/'vision/tracking_q1.jsonl'
    tracks=jsonl(tracked_path) if tracked_path.exists() else []
    for tr in tracks:
        check(tr['frame_id'] in frame_ids,'Tracker operated on an unknown frame')
    xyz=[r['camera_world_pos_m'] for r in rows]
    movement=[1000*math.dist(x,xyz[0]) if hasattr(math,'dist') else
              1000*math.sqrt(sum((a-b)**2 for a,b in zip(x,xyz[0]))) for x in xyz]
    return dict(status='ARCHIVE_CLOCK_AND_STATE_READBACK_PASS',trace_rows=len(rows),archive_original_frames=len(frames),
        runtime_original_writes=outcome['ctrl_write_calls'],runtime_real_mj_steps=outcome['new_mj_steps'],
        source_step_start=rows[0]['source_step'],source_step_end=rows[-1]['source_step'],
        simulation_time_start_s=rows[0]['simulation_time_s'],simulation_time_end_s=rows[-1]['simulation_time_s'],
        all_finger_refs_bit_exact=True,initial_integration_state_bit_exact=True,
        camera_translation_max_mm=max(movement),camera_translation_end_mm=movement[-1],
        frames_with_detector_anchor=anchor_count,tracking_rows=len(tracks),wall_latency_ms={k:stat(v) for k,v in latency.items()},
        same_clock='host monotonic; lockstep with physics at capture unless configuration says otherwise',
        simulation_frame_age_s=stat([f['delivery_time_s']-f['source_time_s'] for f in frames]),
        status_worker=outcome['status'],source_group_id=st['source_group_id'],
        files={str(p.relative_to(root)):sha(p) for p in (raw/'trajectory.jsonl',raw/'observation_result.json',root/'plans/reference_trajectory.json')})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path('.'))
    args=parser.parse_args()
    print(json.dumps(audit(args.root.resolve()),ensure_ascii=False,indent=2,allow_nan=False))


if __name__=='__main__':
    main()
