"""Offline C44 event/feedback/image/quality/board TF audit. No ROS node or device I/O."""
import bisect
import csv
import hashlib
import json
import os
import re
from collections import Counter, defaultdict
from pathlib import Path
import rosbag

ROOT=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
RUN=ROOT/'gen36_wide_board_20261121_c44'
BATCH=ROOT/'gen36_calibration_batch_20261121_c37_c48'
TRACK=ROOT/'gen36_visual_relative_pose_20261121_a01'
OUT=ROOT/'gen36_offline_resume_20261121_a02'
Q='/charuco/quality'
RGB='/bounded_wrist/paired_rgb'
PRO='/bounded_wrist/pair_provenance'
DEP='/supervisor/camera/depth/image_raw'
ACT='/alicia_d/accepted_joint_states'
CMD='/alicia_d/sdk_command'
TF='/tf'
BC='board_tf'

def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for x in iter(lambda: f.read(1024*1024),b''):h.update(x)
    return h.hexdigest()

def median(x):
    vals=sorted(x)
    if not vals:return None
    i=len(vals)//2
    return vals[i] if len(vals)%2 else (vals[i-1]+vals[i])/2

def span(v):
    return [min(v),median(v),max(v)] if v else []

def nearest(times,s):
    i=bisect.bisect_left(times,s)
    return min(times[max(0,i-1):i+1],key=lambda t:abs(t-s))

def main():
    assert os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:1'
    terminal=json.loads((RUN/'terminal.json').read_bytes())
    events=[json.loads(l) for l in (RUN/'events.jsonl').read_text().splitlines()]
    labels=['command','settled','passive_failure_tail_started','passive_failure_tail_finished']
    assert [e['event'] for e in events]==labels
    at=[e['ros_stamp_ns'] for e in events]
    bounds=[('precommand',0,at[0]),('command_to_settled',at[0],at[1]),('settled_to_failure_tail_start',at[1],at[2]),('tail',at[2],at[3]),('nominal_post_hold_search',at[1]+3_000_000_000,at[2])]
    samples=defaultdict(dict); schema=defaultdict(set); q={};positions=defaultdict(dict)
    duplicates=Counter()
    with rosbag.Bag(str(RUN/'evidence.bag'),'r') as bag:
        metadata={t:inf.message_count for t,inf in bag.get_type_and_topic_info().topics.items()}
        # No diagnostics or actuation status payload is requested.
        for topic,m,t in bag.read_messages(topics=[Q,RGB,PRO,DEP,ACT,CMD,TF]):
            arrival=t.to_nsec()
            if topic==TF:
                for tr in m.transforms:
                    if tr.header.frame_id=='camera_link' and tr.child_frame_id=='charuco_board':
                        stamp=tr.header.stamp.to_nsec()
                        duplicates[BC]+=int(stamp in samples[BC])
                        samples[BC][stamp]=arrival
                continue
            if topic in (Q,PRO):
                data=json.loads(m.data);s=data['source_stamp_ns']
                if topic==Q:q[s]=data
                else: assert data['exact_rgb_board_quality'] is True and data['recorded_stamp_ns']==arrival
            else:s=m.header.stamp.to_nsec()
            duplicates[topic]+=int(s in samples[topic]);samples[topic][s]=arrival
            if topic in (DEP,RGB):schema[topic].add((m.width,m.height,m.encoding,m.header.frame_id,len(m.data)==m.step*m.height))
            if topic in (ACT,CMD):positions[topic][s]=dict(zip(m.name,m.position))
    fingerprint=json.loads((RUN/'baseline_geometry.json').read_text())['quality']['camera_model_fingerprint']
    accepted=sorted(samples[ACT]);sdk=sorted(samples[CMD]);rows=[]
    for ns,d in sorted(q.items()):
        r=dict(source_ns=ns,quality_bag_ns=samples[Q][ns],pose_ok=d.get('pose_ok') is True,
               markers=d.get('marker_count',0),corners=d.get('charuco_count',0),edge_px=d.get('edge_clearance_px'),
               rms_px=d.get('reprojection_rms_px'),matched_model=(not d.get('camera_model_change_latched') and
               not d.get('camera_model_error') and d.get('camera_model_fingerprint')==fingerprint),
               board_settings=(d.get('intrinsics_source')=='realsense_runtime' and d.get('board_size')==[12,9] and
               d.get('dictionary_id')=='DICT_5X5_100' and abs(float(d.get('square_length_m',0))-.015)<1e-10 and
               abs(float(d.get('marker_length_m',0))-.01125)<1e-10 and d.get('board_frame')=='charuco_board'))
        for name,key in [('rgb',RGB),('provenance',PRO),('depth',DEP),('board_tf',BC)]:
            r[name+'_bag_ns']=samples[key].get(ns)
        timestamps=[r[x+'_bag_ns'] for x in ('rgb','provenance','board_tf','depth','quality')]
        r['all_recorded']=None not in timestamps
        r['latest_tuple_record_lag_ms']=(max(timestamps)-ns)/1e6 if r['all_recorded'] else None
        r['all_checks_apart_from_corners_at_record']=bool(r['all_recorded'] and 0<=r['latest_tuple_record_lag_ms']<=350 and
            r['pose_ok'] and r['matched_model'] and r['board_settings'] and r['edge_px'] is not None and r['edge_px']>=20 and
            r['rms_px'] is not None and 0<=r['rms_px']<=1.5)
        r['all_including_corners_at_record']=r['all_checks_apart_from_corners_at_record'] and r['corners']>=35
        r['nearest_accepted_delta_ms']=(nearest(accepted,ns)-ns)/1e6
        r['nearest_sdk_delta_ms']=(nearest(sdk,ns)-ns)/1e6
        rows.append(r)
    summary={}
    for label,lo,hi in bounds:
        arr=[r for r in rows if lo<=r['quality_bag_ns']<hi]
        clocks=[r for r in rows if lo<=r['source_ns']<hi]
        fs={tt:[s for s,t in samples[tt].items() if lo<=t<hi] for tt in (ACT,CMD)}
        def ptp(tt):
            return {name:max(x)-min(x) for name in ('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6')
                    for x in [[positions[tt][s][name] for s in fs[tt] if name in positions[tt][s]]] if x}
        summary[label]=dict(interval_ns=[lo,hi],quality_reports_by_bag_time=len(arr),quality_reports_by_exposure=len(clocks),
                           input_window_convention='left closed, right open',
                           pose_ok=sum(r['pose_ok'] for r in arr), corners_span=span([r['corners'] for r in arr]),
                           markers_span=span([r['markers'] for r in arr]),corner_count_ge_35=sum(r['corners']>=35 for r in arr),
                           all_other_checks_pass_at_archival=sum(r['all_checks_apart_from_corners_at_record'] for r in arr),
                           all_checks_pass_at_archival=sum(r['all_including_corners_at_record'] for r in arr),
                           exact_pairs=sum(r['all_recorded'] for r in arr),edge_span_px=span([r['edge_px'] for r in arr if r['edge_px'] is not None]),
                           rms_span_px=span([r['rms_px'] for r in arr if r['rms_px'] is not None]),
                           max_latest_component_age_ms=max((r['latest_tuple_record_lag_ms'] for r in arr if r['all_recorded']),default=None),
                           max_nearest_accepted_distance_ms=max((abs(r['nearest_accepted_delta_ms']) for r in arr),default=None),
                           accepted_joint_messages=len(fs[ACT]),sdk_messages=len(fs[CMD]),accepted_ptp_rad=ptp(ACT),sdk_ptp_rad=ptp(CMD))
    paths=[RUN/k for k in ('evidence.bag','events.jsonl','terminal.json','archive_writer_summary.json','center_J3_precommand_0_board_observation.json','baseline_geometry.json')]
    paths += [TRACK/k for k in ('tracker_pixel_center_stdout.log','tracker_pixel_center_stderr.log','charuco_tracker_pixel_center_candidate.py','charuco_tracker_pixel_center_candidate.binding.json')]
    paths += [BATCH/k for k in ('plan.json','c44_command.json','c44_exit_code.txt','wider_board_step.py','bounded_wrist_response_diagnostic.py','bounded_joint_response_diagnostic.py','bounded_board_centering.py')]
    source_sha={str(p):digest(p) for p in paths+[Path(__file__).resolve()]}
    binding=json.loads((BATCH/'plan.json').read_text())['source_sha256']
    for p in paths:
        if p.parent==BATCH and p.suffix=='.py':
            assert [h for k,h in binding.items() if Path(k).name==p.name]==[source_sha[str(p)]]
    logs={}
    for name in ('tracker_pixel_center_stdout.log','tracker_pixel_center_stderr.log'):
        lines=[]
        for i,line in enumerate((TRACK/name).read_text().splitlines(),1):
            m=re.search(r'\[(\d+)\.(\d+)\]',line)
            if m:
                t=int(m[1])*10**9+int(m[2].ljust(9,'0')[:9])
                if at[0]<=t<=at[-1]:lines.append([i,line])
        logs[name]=lines
    eligible=[r['source_ns'] for r in rows if r['all_including_corners_at_record']]
    result=dict(clock='Archived ROS nanoseconds, no current ROS clock',event_times_ns=dict(zip(labels,at)),frames=summary,
                image_schemas={k:list(v) for k,v in schema.items()},bag_topic_counts=metadata,duplicate_source_stamps=dict(duplicates),
                last_qualifying_source_ns=max(eligible),last_qualifying_source_before_settled_ms=(at[1]-max(eligible))/1e6,
                exact_failure_reason=terminal['reason'],terminal_status=terminal['status'],commands=terminal['commands_published'],
                actual_delta_deg=events[1]['actual_delta_deg'],archiver=terminal['archive_writer'],tracker_log_lines=logs,source_sha256=source_sha)
    for p in (OUT/'c44_observation_audit.json',OUT/'c44_observation_frames.csv'):
        if p.exists():raise FileExistsError(str(p))
    with (OUT/'c44_observation_frames.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    with (OUT/'c44_observation_audit.json').open('x') as f:json.dump(result,f,ensure_ascii=False,indent=2)
    print(json.dumps(summary['settled_to_failure_tail_start'],ensure_ascii=False))
if __name__=='__main__':main()
