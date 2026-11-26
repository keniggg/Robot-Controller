"""Recompute PILOT-02 evidence from an extracted archive using only Python stdlib."""
import argparse
import ast
from collections import Counter
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
import struct

EXPECTED_REF='a9ea47ddf345f25a30705c15283221d96a8434e398e85a6a27dc2e0324f3e99f'
EXPECTED_STATE='ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
STEP0=228
STEP_END=859
DT=.002
WALL_FIELDS=('capture_started_ns','capture_complete_ns','rgbd_persisted_ns','enqueue_ns',
             'inference_started_ns','inference_complete_ns','published_ns','received_ns','used_ns','processing_completed_ns')
MODELS={'numpy':'1.24.4','mujoco':'3.2.3','cv2':'4.13.0','torch':'2.4.1+cpu',
        'ultralytics':'8.4.80','matplotlib':'3.7.5'}
COMPLETED='OBSERVATION_PLANNED_SCHEDULE_COMPLETED'


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda:stream.read(1024*1024),b''):
            digest.update(data)
    return digest.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()] if path.is_file() else []


def packed(values):
    return struct.pack('<%dd'%len(values),*map(float,values))


def relative(root, scope, ref):
    s=PurePosixPath(str(ref).replace('\\','/'))
    if s.is_absolute() or (s.parts and s.parts[0].endswith(':')):
        parts=s.parts
        names=[i for i,v in enumerate(parts) if v.startswith('SIM-VT-OBS-PILOT-02_')]
        need(len(names)==1, 'Absolute file reference not within PILOT-02: '+str(ref))
        s=PurePosixPath(*parts[names[0]+1:])
        scope=root
    need(not s.is_absolute() and '..' not in s.parts,'Unsafe reference: '+str(ref))
    for d in scope,root:
        p=d.joinpath(*s.parts)
        if p.is_file():
            need(root in p.resolve().parents,'File escapes extracted archive: '+str(ref))
            return p
    raise FileNotFoundError(str(ref))


def referenced(root, scope, ref):
    q=relative(root,scope,ref['path'])
    need(sha(q)==ref['sha256'],'Reference hash differs: '+q.name)
    return q


def stat(values):
    z=sorted(values)
    if not z:
        return None
    mid=len(z)//2
    return dict(n=len(z),minimum=z[0],median=(z[mid] if len(z)%2 else (z[mid-1]+z[mid])/2.),
                p95=z[math.ceil(.95*len(z))-1],maximum=z[-1])


def array_header(path, expected_shape):
    with path.open('rb') as stream:
        need(stream.read(6)==b'\x93NUMPY','File is not standard numeric .npy: '+path.name)
        major,minor=stream.read(2)
        need(major in (1,2,3) and minor==0,'Unknown .npy version')
        n=struct.unpack('<H' if major==1 else '<I',stream.read(2 if major==1 else 4))[0]
        need(0<n<=65536,'Unreasonably large .npy header')
        hdr=ast.literal_eval(stream.read(n).decode('utf8' if major==3 else 'latin1').strip())
        need(hdr['shape']==expected_shape and not hdr['fortran_order'],'Array shape/order differs: '+path.name)
        size=stream.tell()
        if expected_shape==(146,):
            payload=stream.read()
            need(len(payload)==146*8 and hdr['descr']=='<f8','Capture state is not binary64')
            return payload
        allowed={'<f4':4,'<f8':8,'|b1':1,'|u1':1}
        need(hdr['descr'] in allowed and path.stat().st_size-size==math.prod(expected_shape)*allowed[hdr['descr']],
             'Raster .npy layout or data length differs: '+path.name)
        return None


def evidence(root, folder, row):
    paths={key:referenced(root,folder,dict(path=row[key+'_path'],sha256=row[key+'_sha256']))
           for key in ('rgb','depth','support','capture_state')}
    with paths['rgb'].open('rb') as stream:
        header=stream.read(33)
        need(header[:16]==b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR' and
             struct.unpack('>II',header[16:24])==(653,489) and header[24:26]==b'\x08\x02',
             'RGB is not original 653x489 truecolour PNG')
    need(row['camera_id']=='unknown_rgbd' and row['camera_intrinsics']['depth_unit']=='m','Camera or depth units differ')
    for key in ('depth','support'):
        array_header(paths[key],(489,653))
    return array_header(paths['capture_state'],(146,))


def ordered(row):
    known=[row[key] for key in WALL_FIELDS if row.get(key) is not None]
    need(all(type(v) is int and v>0 for v in known) and known==sorted(known),'Reversed wall clock')
    need(all(row.get(k) is not None for k in WALL_FIELDS if not k.startswith('inference_')),'Missing delivery event')
    need(row['processing_completed_ns']>row['capture_started_ns'] and row['consumer_completed'],'Unfinished consumption')
    infer_values=(row['inference_started_ns'],row['inference_complete_ns'])
    need((all(k is not None for k in infer_values) if row['detection_scheduled'] else
          all(k is None for k in infer_values)),'Unscheduled frame shows inference or scheduled one lacks it')


def attempt_counts(root, run):
    raw=root/'raw'
    counts={}
    for folder in sorted(p for p in raw.glob('physical*') if p.is_dir()):
        launcher=root/'runs'/(folder.name+'_launch.json')
        need(launcher.is_file(),'Missing exclusive physical attempt launch record')
        l=read(launcher)
        need(l['physical_runs_max']==1 and l['retry_only_with_zero_writes_and_zero_steps'],'Attempt policy changed')
        lock=root/'audit'/(folder.name+'_source_manifest.json')
        need(sha(lock)==l['policy_manifest_sha256'],'Attempt manifest digest mismatch')
        if (folder/'observation_result.json').is_file():
            x=read(folder/'observation_result.json')
            counts[folder.name]=[x['new_mj_steps'],x['ctrl_write_calls']]
        else:
            x=read(folder/'bootstrap_or_worker_exception.json')
            need(x['worker_dispatched'] is False and x['new_mj_steps']==x['ctrl_write_calls']==0,
                 'No usable zero-attempt receipt')
            counts[folder.name]=[0,0]
        need((folder/'isolation_result.json').is_file(),'Missing attempt isolation readback')
        iso=read(folder/'isolation_result.json')
        need(iso['source_manifest_sha256']==l['policy_manifest_sha256'],'Attempt not bound to manifest')
        need(iso['sandbox']['private_namespace_verified'] and not iso['seccomp']['network_syscalls_permitted']
             and not any(iso[k] for k in ('source_changed','import_violations','boundary_attempts')),'Isolation scope unverified')
    need(run.name in counts and list(counts)[-1]==run.name,'Final measured attempt label differs')
    need(sum(any(v) for v in counts.values())<=1,'Multiple attempts reported movement or actuator writes')
    return counts


def check_ready(root,out,release,result,src):
    boot=read(referenced(root,out,release['bootstrap']))
    engine=read(referenced(root,out,release['engine_binding']))
    need(boot['status']=='COMBINED_PROCESS_BOOTSTRAP_PASS' and boot['numpy_present_at_entry'] is False
         and boot['original_worker_imported_after_runtime_setup'] and result['execution_pid']==release['pid']==boot['pid']==engine['pid'],
         'Combined process identity was not preserved')
    need(engine['status']=='ENGINE_CANONICAL_NUMERIC_PASS' and engine['numpy_is_canonical'] and
         engine['mujoco_is_canonical'] and engine['numpy_module_sha256']==boot['module_origins']['numpy']['sha256']
         and engine['mujoco_module_sha256']==boot['module_origins']['mujoco']['sha256'],'Original engine numerical origins differ')
    need(boot.get('expected_versions')==MODELS and
         all(boot['module_origins'][key]['version']==version for key,version in MODELS.items()),
         'Combined process dependency versions differ')
    need(boot['ready_monotonic_ns']<=release['monotonic_ns'] and release['seconds_remaining_before_run']>0.,
         'Combined preflight timings are not bounded')
    warm=release['warmup']
    pre=release['first_delivered_frame']
    need(warm['sequence_phase']=='WARMUP' and warm['frame_id']==-2 and warm['status']=='WARMUP_COMPLETE'
         and warm['inference_complete_ns']>=warm['inference_started_ns'],'Warmup did not execute')
    need(pre['frame_id']==-1 and pre['sequence_phase']=='PREFLIGHT' and pre['run_id']==release['run_id']
         and pre['source_step']==pre['delivery_step']==STEP0 and pre['source_time_s']==pre['delivery_time_s']==src['simulation_time_s']
         and pre['detection_status'] in ('no_detection','qualified_anchor','accepted_mask_quality_failed'),'Preflight identity/status invalid')
    ordered(pre)
    need(warm['inference_complete_ns']<=pre['capture_started_ns']<=pre['processing_completed_ns']<=release['monotonic_ns'],
         'Warmup and preflight phase clocks cross')
    pre_dir=out/'vision_preflight'
    need(evidence(root,pre_dir,pre)==packed(src['state']),'Preflight capture does not bind full source')
    need(rows(pre_dir/'frames.jsonl')==[pre] and read(pre_dir/'warmup/receipt.json')==warm,
         'Same-process receipt does not match the actual preflight stage ledgers')
    warm_state=referenced(root,pre_dir,dict(path=warm['integration_state_path'],sha256=warm['integration_state_sha256']))
    need(array_header(warm_state,(146,))==packed(src['state']) and warm['integration_state_sha256']==pre['capture_state_sha256'],
         'Warmup did not consume the same frozen state')
    for key in ('raw_rgb','raw_depth'):
        referenced(root,pre_dir,dict(path=warm[key+'_path'],sha256=warm[key+'_sha256']))
    need(all(tr['frame_id']==-1 and tr['frame_uid']==pre['frame_uid'] and 'q1_state' in tr
             for tr in rows(pre_dir/'tracking_q1.jsonl')) and
         {tr['method'] for tr in rows(pre_dir/'tracking_q1.jsonl')}=={'V1','V2'},
         'Preflight did not reach both V1 and V2 with Q1 outputs')
    reset=release['sequence_reset']
    need(read(out/'vision/sequence_reset.json')==reset and reset['status']=='RUN_SEQUENCE_READY' and
         all(reset[k] for k in ('scheduler_reset','consumer_history_reset','tracker_and_q1_histories_reset','resources_reused')) and
         reset['first_run_frame_id']==0 and reset['preflight_frame_uid']==pre['frame_uid'] and
         not reset['prior_data_reused_as_formal_exposure'] and reset['resource_identity']['process_pid']==release['pid'],
         'RUN transition did not reset and reuse the same resources')
    need(release['actual_mj_step_calls']==release['actual_ctrl_write_calls']==0 and
         release['complete_source_integration_vector_unchanged'] and release['source_ctrl_unchanged'] and
         release['clock_s']==src['simulation_time_s'],'Preflight injected writes or motion')
    return pre


def check_frames(root, out, trace, result, src, pre):
    folder=out/'vision'
    frames=rows(folder/'frames.jsonl')
    detections=rows(folder/'detections.jsonl')
    all_tracks=rows(folder/'tracking_q1.jsonl')
    raw_events=rows(folder/'events.jsonl')
    events={(row['frame_id'],row['event']):row for row in raw_events}
    need(len(events)==len(raw_events),'Duplicated timed events')
    tracks={(row['frame_id'],row['method']):row for row in all_tracks}
    completed_frames=sum(frame['consumer_completed'] for frame in frames)
    need(len(tracks)==len(all_tracks)==2*completed_frames,'Duplicate or missing tracking events')
    need(len(frames)==len(detections) and completed_frames==result['complete_visual_capture_calls'],
         'Capture/detector/worker count conflict')
    dropped_frames=len(frames)-completed_frames
    need(dropped_frames in (0,1) and (not dropped_frames or
         not result['physical_component_completed'] and not frames[-1]['consumer_completed']),
         'Incomplete capture can appear only at the stopped boundary')
    if result['physical_component_completed']:
        need(len(frames)==26,'Completed schedule exposure count differs')
    names=set()
    anchor_count=0
    detector_counts=Counter()
    quality=Counter()
    updates=Counter()
    latencies={key:[] for key in ('capture_to_publish','capture_to_receive','capture_to_use','capture_to_processing_completed','frame_age_sim_s','physics_wait')}
    for i,frame in enumerate(frames):
        name=frame['frame_uid']
        k=(i*500+14)//15
        need(name and name not in names and frame['frame_id']==i and frame['sequence_phase']=='RUN' and
             frame['run_id']==result['run_id'],'Run frame identity conflict')
        names.add(name)
        need(k<len(trace) and frame['source_step']==STEP0+k and frame['source_time_s']==trace[k]['simulation_time_s'],
             'Unscheduled lockstep source time')
        need(frame['synchronization']=='LOCKSTEP_PHYSICS_WAIT' and frame['formal_run_exposure'],'Unexpected delivery mode')
        saved=evidence(root,folder,frame)
        needed=packed([trace[k]['simulation_time_s']]+trace[k]['qpos']+trace[k]['qvel'])
        need(saved[:len(needed)]==needed,'Captured state geometry differs from physical trace')
        if i==0 and pre:
            need(name!=pre['frame_uid'] and frame['capture_started_ns']>pre['processing_completed_ns']
                 and saved==packed(src['state']),'Run first frame is not fresh same-state exposure')
        if frame['consumer_completed']:
            need(frame['delivery_step']==frame['source_step'] and frame['delivery_time_s']==frame['source_time_s']
                 and not frame['outputs_affect_control'] and frame['decision_completed_before_simulation_resumes']
                 and not frame['frame_dropped'],'Unexpected lockstep completion semantics')
            ordered(frame)
            if k+1<len(trace):
                need(frame['processing_completed_ns']<=trace[k+1]['monotonic_ns'],'Capture bridged across the next physics row')
        else:
            need(frame['frame_dropped'] and frame['processing_completed_ns'] is None and frame['terminal_reason'],
                 'Stopped capture incorrectly claims complete online use')
        detect=detections[i]
        need(detect['frame_id']==i and detect['status']==frame['detection_status'] and
             detect['scheduled']==frame['detection_scheduled']==(i%3==0),'Wrong frozen detector cadence')
        if i%3==0:
            need(detect['input_sha256']==frame['rgb_sha256'],'YOLO did not use hashed original exposure')
        detector_counts[detect['status']]+=1
        accepted=bool(frame['accepted_detector_anchor'])
        need(accepted==bool(detect['accepted_detector_anchor']),'Anchor counter disagrees')
        anchor_count+=accepted and frame['consumer_completed']
        if not frame['consumer_completed']:
            continue
        for method in ('V1','V2'):
            t=tracks[(i,method)]
            need(t['processing_completed_ns']==frame['processing_completed_ns'] and t['used_ns']==frame['used_ns'] and
                 t['received_ns']==frame['received_ns'] and t['source_step']==frame['source_step'],'Track and consume stages diverge')
            quality[method+':'+str(t['q1_state'])]+=1
            if t['tracker_valid']:
                updates[method]+=1
            if not anchor_count:
                need(t['tracker_valid'] is False and t['mask'] is None and not t['detector_valid'] and
                     t['visual_reject_reason']=='no_accepted_detector_initialization','Fresh tracking depended on non-run anchor')
        for f in ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
                  'inference_complete_ns','published_ns','received_ns','used_ns','processing_completed_ns'):
            if frame.get(f) is not None:
                e=events[(i,f)]
                need(e['at_monotonic_ns']==frame[f] and e['source_step']==frame['source_step'],'Stage timestamp disagrees with event ledger')
        for k,field in (('capture_to_publish','published_ns'),('capture_to_receive','received_ns'),
                        ('capture_to_use','used_ns'),('capture_to_processing_completed','processing_completed_ns')):
            latencies[k].append((frame[field]-frame['capture_started_ns'])/1e6)
        latencies['frame_age_sim_s'].append(frame['observation_age_at_use_sim_s'])
        latencies['physics_wait'].append(frame['camera_step_wait_wall_ns']/1e6)
    return dict(run_frames=len(frames),completed_run_frames=completed_frames,dropped_frames=dropped_frames,
                scheduled_yolo=sum(r['detection_scheduled'] and r['inference_complete_ns'] is not None for r in frames),
                detector_counts=dict(detector_counts),anchors=anchor_count,tracker_updates=dict(updates),q1_states=dict(quality),
                latency_values={k:stat(v) for k,v in latencies.items()},units={k:('s' if k=='frame_age_sim_s' else 'ms') for k in latencies})


def audit(root, out):
    counts=attempt_counts(root,out)
    outcome_path=out/'observation_result.json'
    if not outcome_path.is_file():
        return dict(status='ARCHIVE_BOOTSTRAP_FAILURE_READBACK_PASS',attempt_counts=counts,trace_rows=0,run_frames=0)
    result=read(outcome_path)
    sourcefile=root/'evidence/observed_start.json'
    schedulefile=root/'plans/reference_trajectory.json'
    tracefile=out/'trajectory.jsonl'
    src=read(sourcefile)
    schedule=read(schedulefile)
    trace=rows(tracefile)
    need(sha(sourcefile)==result['source_snapshot']['sha256']==EXPECTED_STATE and
         sha(schedulefile)==result['commanded_references']['sha256']==EXPECTED_REF and
         sha(tracefile)==result['trajectory']['sha256'],'Lineage hashes disagree')
    complete=result['status']==COMPLETED
    need(result['physical_component_completed']==complete and result['complete_admitted_sequence']==complete,'Inconsistent completion receipt')
    n=result['new_mj_steps']
    nwrites=result['ctrl_write_calls']
    need(0<=n<=STEP_END and n<=nwrites<=n+int(not complete) and result['real_mj_step_calls']==n,
         'Physical clock/counters do not bind to original calls')
    need(len(trace)==n+1 or (not complete and len(trace)==n and (out/'nonfinite_trigger.npz').is_file()),
         'Terminal trace drop without a nonfinite trigger')
    initial=read(out/'start_snapshot.json')
    need(len(initial['state'])==146 and packed(initial['state'])==packed(src['state']) and
         all(packed(initial[k])==packed(src[k]) for k in ('qpos','qvel','ctrl')),'Restored initial vector differs')
    need(result['source_step']==STEP0 and result['terminal_source_step']==STEP0+n and
         abs(result['terminal_simulation_time_s']-src['simulation_time_s']-n*DT)<1e-10,'Terminal source clock differs')
    prior_ctrl=src['ctrl']
    transitions=0
    for i,x in enumerate(trace):
        j=max(0,i-1)
        need(x['step']==i and x['source_step']==STEP0+i and x['applied_reference_index']==j and
             abs(x['simulation_time_s']-src['simulation_time_s']-i*DT)<1e-10 and
             x['phase']==schedule['samples'][i]['phase'] and x['run_id']==result['run_id'] and
             packed(x['ctrl'])==packed(schedule['samples'][j]['arm_position_rad']+src['ctrl'][6:]),
             'Actual step or ctrl differs from archived reference index')
        if i:
            need(x['monotonic_ns']>trace[i-1]['monotonic_ns'],'Physical monotonic timestamps go backwards')
        transitions+=int(packed(x['ctrl'])!=packed(prior_ctrl))
        prior_ctrl=x['ctrl']
    if complete:
        need(n==nwrites==STEP_END and transitions==result['ctrl_values_changed'] and not result['finger_reference_changed']
             and all(x['active_support'] and not x['actual_robot_target_contact'] and not x['guard_failure'] for x in trace),
             'Completed trace has incomplete state, contact or missing support')
    if n or nwrites:
        need(result['same_process_preflight'] is not None and result['first_actual_reference_write'] is not None,
             'Attempt acted without stage gates')
    pre=None
    if result['same_process_preflight']:
        rc=read(referenced(root,out,result['same_process_preflight']))
        need(rc['status']=='SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS','Preflight status differs')
        pre=check_ready(root,out,rc,result,src)
    if result['first_actual_reference_write']:
        first=read(referenced(root,out,result['first_actual_reference_write']))
        need(first['status']=='PASS' and first['same_process_preflight'] and first['first_ctrl_call_returned'] and
             first['actual_ctrl_write_calls']==1 and first['actual_mj_step_calls']==0 and
             first['pid']==result['execution_pid']==rc['pid'] and first['run_id']==rc['run_id']==result['run_id'],
             'Invalid sequence of first actual write')
        need(first['reference_index']==0 and first['source_time_s']==src['simulation_time_s'] and
             all(first[k] for k in ('exact_prior_reference','exact_admitted_reference','actual_qpos_unchanged',
                                   'actual_qvel_unchanged','source_time_unchanged')) and
             packed(first['ctrl_before'])==packed(first['ctrl_written'])==packed(src['ctrl']) and
             first['preflight']['sha256']==result['same_process_preflight']['sha256'],
             'First write is not an exact reference handoff')
        need(pre and rc['monotonic_ns']<first['monotonic_ns'],'First reference write preceded preflight')
        formal=rows(out/'vision/frames.jsonl')
        need(formal and formal[0]['processing_completed_ns']<=first['monotonic_ns'],
             'First reference write preceded formal exposure consumption')
        if n:
            need(first['monotonic_ns']<trace[1]['monotonic_ns'],'First integration preceded first confirmed reference write')
    return dict(status='PILOT02_ARCHIVE_READBACK_PASS',attempt_counts=counts,worker_status=result['status'],
                guard_or_failure=None if complete else result['termination_reason'],
                physics_steps=n,control_writes=nwrites,trace_rows=len(trace),frozen_ref_sha256=EXPECTED_REF,
                integrated_start_s=src['simulation_time_s'],integrated_end_s=result['terminal_simulation_time_s'],
                single_process_preflight=pre is not None,run_vision=check_frames(root,out,trace,result,src,pre),
                clock_scope='same host monotonic timestamps; lockstep physics; simulated age is separate',
                wall_seconds=result['wall_timing'],no_new_runtime_calls=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--attempt',default='physical')
    args=p.parse_args()
    root=args.root.resolve()
    print(json.dumps(audit(root,root/'raw'/args.attempt),indent=2,ensure_ascii=False,allow_nan=False))
