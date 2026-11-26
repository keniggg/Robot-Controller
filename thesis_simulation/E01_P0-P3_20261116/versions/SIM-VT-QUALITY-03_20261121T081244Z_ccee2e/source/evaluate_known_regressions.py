"""Replay Q2 from sealed observations, then assess unchanged candidate masks offline."""
import argparse
import csv
from collections import Counter, defaultdict
import json
import io
import os
from pathlib import Path
import sys
import time
import hashlib

import cv2
import numpy as np

from regression_inputs import (
    CONTACT, TRAJ, TRACK, QUALITY, METHODS, SealedParents, csv_rows, digest,
    json_obj, jsonl, keyed, load_sequences, require,
)

VT='SIM-E03-B-VT-01_20261119T024013Z_06829a'
POLICIES={'Q0':'q0_state','Q1':'q1_state','Q-age':'q_age_state','Q2':'q2_state','AllReject':'all_reject_state'}
DIAGNOSTIC_IOU=0.5
STATES=('VALID','REJECTED','UNKNOWN','UNCERTAIN')


def save(path, data):
    with path.open('x',encoding='utf-8') as out:
        json.dump(data,out,ensure_ascii=False,indent=2,allow_nan=False)
        out.write('\n')


def table(path,rows):
    require(rows,'Cannot write empty result table')
    with path.open('x',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class PrivacyBoundary:
    """Only the current sensor and mask bytes may cross to the frozen candidate gate."""
    def __init__(self, out):
        self.allow=set()
        self.out=out
        self.reads=0

    def check(self,event,args):
        if event=='import' and args[0].lower().startswith(('mujoco','ultralytics','torch','rospy')):
            raise RuntimeError('Image-only gate import restriction')
        if event in ('subprocess.Popen','socket.connect','os.system'):
            raise PermissionError('External action denied in image-only gate')
        if event!='open' or isinstance(args[0],int):
            return
        path,_,flags=args
        path=Path(os.fsdecode(path)).resolve()
        if flags is not None and flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT):
            if self.out in path.parents:
                return
        elif path in self.allow:
            self.reads+=1
            return
        raise PermissionError('Outside current-frame whitelist: '+str(path))


def data(versions,ref):
    path=(versions/ref['path']).resolve(strict=True)
    require(versions in path.parents,'Outside sealed parents')
    payload=path.read_bytes()
    require(hashlib.sha256(payload).hexdigest()==ref['sha256'],'Sealed byte mismatch: '+ref['path'])
    return payload


def npy(versions,ref):
    return np.load(io.BytesIO(data(versions,ref)),allow_pickle=False) if ref else None


def prep(versions,out,only):
    out.mkdir(parents=True)
    for meta,frames in load_sequences(versions,only):
        name=f"{meta['sequence']}__{meta['observation_branch']}.json"
        path=out/name
        save(path,{'metadata':meta,'frames':frames})
        print(meta['sequence'],meta['observation_branch'],len(frames),
              'approved new anchors',sum(f['anchor_newly_delivered'] for f in frames),flush=True)
    manifests={p.name:digest(p) for p in sorted(out.glob('*.json'))}
    require(bool(manifests),'No archived input sequences')
    save(out/'observation_input_seal.json',dict(files=manifests,truth_opened=False,archive_format='path relative to versions/', new_detector_calls=0))


def gates(root,versions,manifests,out,config_path,_only):
    from region_support_q2 import RegionSupportQ2
    config=json_obj(config_path)
    seal=json_obj(manifests/'observation_input_seal.json')
    inputs=[]
    for name,sha in seal['files'].items():
        path=manifests/name
        require(digest(path)==sha,'Changed observation-only manifest')
        group=json_obj(path)
        if not _only or group['metadata']['sequence'] in _only:
            inputs.append(group)
    require(inputs,'No input selected')
    out.mkdir(parents=True)
    config_sha=digest(config_path)
    code_path=root/'source/region_support_q2.py'
    code_sha=digest(code_path)
    input_sha=digest(manifests/'observation_input_seal.json')
    protocol_path=root/'configs/minimal_change_protocol.json'
    protocol=json_obj(protocol_path)
    protocol_sha=digest(protocol_path)
    require(protocol['status']=='FROZEN_BEFORE_CANDIDATE_SCORING' and protocol['branch']=='B_Q2_REGION_SUPPORT_ONLY'
        and protocol['source']['sha256']==code_sha and protocol['configuration']['sha256']==config_sha
        and protocol['frozen_iou_minimum']==DIAGNOSTIC_IOU,'Candidate gate or configuration differs from frozen protocol')
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    boundary=PrivacyBoundary(out)
    sys.addaudithook(boundary.check)
    begin=time.perf_counter()
    num=0
    n_anchor=0
    decisions_digest=hashlib.sha256()
    with (out/'q2_decisions.jsonl').open('xb') as stream:
        for seq in inputs:
            m=seq['metadata']
            gates_by_method={key:RegionSupportQ2(config) for key in METHODS}
            anchors=Counter()
            for frame in seq['frames']:
                refs=[frame['rgb'],frame['accepted_anchor'],*(r['candidate_mask'] for r in frame['methods'].values())]
                boundary.allow={(versions/r['path']).resolve(strict=True) for r in refs if r}
                rgb=cv2.imdecode(np.frombuffer(data(versions,frame['rgb']),dtype=np.uint8),cv2.IMREAD_COLOR)
                require(rgb is not None,'Archived RGB decode failed')
                anchor=npy(versions,frame['accepted_anchor'])
                n_anchor+=int(anchor is not None)
                for method,g in gates_by_method.items():
                    obs=frame['methods'][method]
                    mask=npy(versions,obs['candidate_mask'])
                    if anchor is not None:
                        require(anchor.dtype==np.bool_ and anchor.shape==rgb.shape[:2],'Bad anchor raster')
                        g.anchor(rgb,anchor)
                        anchors[method]+=1
                    raw=g.evaluate(rgb,mask)
                    require(isinstance(raw,dict) and 'status' in raw,'Q2 contract failure')
                    selected=raw['status']
                    require(selected in STATES,'Q2 status unrecognized')
                    q1=obs['q1_state']
                    gated=selected if q1=='VALID' else ('UNKNOWN' if q1=='UNCERTAIN' else q1)
                    require(gated in STATES and (mask is not None or gated!='VALID'), 'Invalid gated visual availability')
                    row={
                        **{k:m[k] for k in ('sequence','observation_branch','rollout_id','physical_source_group_id',
                                            'trajectory_family_id','initialization_group_id','parent_snapshot_id','object_instance_id')},
                        **{k:frame[k] for k in ('frame_id','frame_uid','source_step','source_time_s','delivery_step','delivery_time_s','rgb','depth',
                                               'anchor_newly_delivered','accepted_anchor')},
                        'method':method, **obs,
                        'q2_raw_status':selected,'q2_state':gated,'q2_features':raw,
                        'all_reject_state':'REJECTED','q2_visual_available':gated=='VALID',
                        'q2_visual':obs['candidate_mask'] if gated=='VALID' else None,
                        'q2_is_new_observation':gated=='VALID' and obs['is_new_observation'],
                        'q2_anchor_updates_so_far':anchors[method],
                    }
                    raw=(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n').encode('utf-8')
                    stream.write(raw)
                    decisions_digest.update(raw)
                    num+=1
    save(out/'q2_prediction_seal.json',dict(status='PASS',q2_config_sha256=config_sha,q2_code_sha256=code_sha,
        observation_input_seal_sha256=input_sha,pre_registered_protocol_sha256=protocol_sha,
        decisions_sha256=decisions_digest.hexdigest(),scored_rows=num,actual_delivered_anchors=n_anchor,
        only_archived_rgb_and_masks_read=True,evidence_assets_read=boundary.reads,supervision_loaded=False,
        runtime_sec=time.perf_counter()-begin,new_mj_steps=0,new_yolo_calls=0))


def truth_metadata(reader):
    labels={}
    contact=reader.path(CONTACT,'results/coobs/exposure_evaluation.csv')
    visibility=keyed(reader.jsonl(CONTACT,'supervision/visible_frames.jsonl'),('frame_id',))
    for row in csv_rows(contact):
        fid=int(row['frame_id']); key=('CONTACT','nominal',row['method'],fid)
        meta=visibility[fid,]
        truth=reader.ref(CONTACT,row['supervision_visible_mask_path'],row['supervision_visible_mask_sha256']) if row['supervision_visible_mask_path'] else None
        labels[key]=dict(truth=truth,truth_evaluable=row['truth_evaluable']=='True',iou=nullable(row['mask_iou']),
            clip=meta['fov_truncated'], fov_coverage=meta.get('fov_coverage_ratio'), contact=row['active_contact_at_exposure']=='True')
    for row in csv_rows(reader.path(TRAJ,'results/quality_assessment/quality_per_exposure.csv')):
        key=row['scenario'],row['observation_branch_id'],row['method'],int(row['frame_id'])
        truth=reader.ref(TRAJ,row['truth_path'],row['truth_sha256'])
        labels[key]=dict(truth=truth,truth_evaluable=row['truth_evaluable']=='True',iou=nullable(row['iou']),
            clip=row['fov_truncated']=='True' if row['fov_truncated'] else None,fov_coverage=nullable(row['fov_coverage']),
            contact=False,held_span_s=float(row['held_span_s']))
    for row in csv_rows(reader.path(QUALITY,'evaluation/frame_metrics.csv')):
        if row['trial'] not in ('view_contact_01','view_clip_01') or row['method'] not in METHODS:
            continue
        key=row['trial'],'nominal_archive',row['method'],int(row['frame_id'])
        truth=reader.ref(VT,row['gt_visible_mask']) if row['gt_visible_mask'] else None
        labels[key]=dict(truth=truth,truth_evaluable=bool(truth),iou=nullable(row['mask_iou']),clip=row['gt_fov_truncated']=='True',
            fov_coverage=nullable(row['gt_in_frame_fraction']),contact=row['source_physical_contact']=='True',
            held_span_s=float(row['sample_to_next_sample_s']))
    return labels


def nullable(text):
    return float(text) if text else None


def score_mask(versions,pred,truth):
    p=npy(versions,pred)
    t=npy(versions,truth)
    p_area=int(np.count_nonzero(p)) if p is not None else None
    t_area=int(np.count_nonzero(t)) if t is not None else None
    if p is None or t is None:
        return dict(tp=None,fp=None,fn=None,precision=None,recall=None,iou=None,pred_area_px=p_area,truth_area_px=t_area)
    require(p.shape==t.shape and p.dtype==np.bool_,'Inconsistent mask domain')
    t=t.astype(bool,copy=False)
    tp=int(np.count_nonzero(p & t))
    fp,fn=p_area-tp,t_area-tp
    return dict(tp=tp,fp=fp,fn=fn,precision=tp/p_area if p_area else None,recall=tp/t_area if t_area else None,
                iou=tp/(tp+fp+fn) if tp+fp+fn else None,pred_area_px=p_area,truth_area_px=t_area)


def divide(n,d):
    return n/d if d else None


def segments(rows, predicate):
    group=[]
    for row in rows:
        if predicate(row):
            group.append(row)
        elif group:
            yield group
            group=[]
    if group:
        yield group


def verify_coobs(reader,groups):
    output=[]
    timeline=list(csv_rows(reader.path(CONTACT,'results/coobs/coobservation_segments.csv')))
    legacy=list(csv_rows(reader.path(QUALITY,'evaluation/contact_timeline.csv')))
    for (seq,branch,method),entries in groups.items():
        by_frame={r['frame_id']:r for r in entries}
        if seq=='CONTACT':
            scopes=['current_vision_tactile_candidate','qualified_contact_sampled_coobs']
            pieces=defaultdict(list)
            for row in timeline:
                if row['method']!=method or row['kind']!='online_atomic_by_exposure':
                    continue
                frame=int(row['first_frame_id'])
                require(frame==int(row['last_frame_id']),'Nonatomic historical exposure interval')
                pieces[frame].append((float(row['start_sim_time_s']),float(row['end_sim_time_s'])))
        elif seq=='view_contact_01':
            scopes=['current_vision_tactile_candidate','qualified_contact_sampled_coobs']
            pieces=defaultdict(list)
            for row in legacy:
                if row['method']!=method or row['policy']!='Q0' or row['gate_tracker_nonzero_overlap']!='True':
                    continue
                frame=int(row['tracker_evidence_frame_id'])
                start=float(row['decision_time_s'])
                pieces[frame].append((start,start+float(row['decision_interval_s'])))
        else:
            continue
        for policy,col in POLICIES.items():
            for scope in scopes:
                included=[]
                for frame,intervals in pieces.items():
                    r=by_frame[frame]
                    if r[col]!='VALID':
                        continue
                    if scope=='qualified_contact_sampled_coobs' and not (r['physical_contact_at_exposure'] and r['quality_label']=='GOOD'):
                        continue
                    included.extend((a,b,frame) for a,b in intervals)
                included.sort()
                merged=[]
                for a,b,_ in included:
                    if merged and a-merged[-1][1]<=1e-8:
                        merged[-1][1]=max(b,merged[-1][1])
                    else:
                        merged.append([a,b])
                ids=sorted({fid for _,_,fid in included})
                output.append(dict(sequence=seq,branch=branch,method=method,policy=policy,scope=scope,
                    count_unique_exposures=len(ids),first_frame_id=ids[0] if ids else None,last_frame_id=ids[-1] if ids else None,
                    first_last_exposure_span_s=by_frame[ids[-1]]['source_time_s']-by_frame[ids[0]]['source_time_s'] if ids else None,
                    duration_s=round(sum(b-a for a,b in merged),12), longest_contiguous_s=round(max((b-a for a,b in merged),default=0),12),
                    delivery_clock_scope='actual recorded CONTACT candidate decisions, offline gate substitution' if seq=='CONTACT'
                                         else 'historical nominal delivery replay, offline gate substitution'))
    return output


def statistics(group,seq,branch,method):
    stats=[]
    for pol,state in POLICIES.items():
        accept=lambda row:row[state]=='VALID'
        good=[r for r in group if r['quality_label']=='GOOD']
        bad=[r for r in group if r['quality_label']=='BAD']
        good_accept=sum(map(accept,good)); bad_accept=sum(map(accept,bad))
        rejected_good=[r for r in good if r[state]=='REJECTED']
        unknown_good=[r for r in good if r[state] in ('UNCERTAIN','UNKNOWN')]
        bad_runs=list(segments(group,lambda r:r['quality_label']=='BAD'))
        first_bad=bad_runs[0][0] if bad_runs else None
        first_reject=next((r for r in bad_runs[0] if r[state]=='REJECTED'),None) if bad_runs else None
        first_withheld=next((r for r in bad_runs[0] if not accept(r)),None) if bad_runs else None
        reacquire=next((r for r in group if first_bad and r['frame_id']>bad_runs[0][-1]['frame_id']
                               and accept(r) and r['quality_label']=='GOOD'),None)
        accepted_bad_runs=list(segments(group,lambda r:r['quality_label']=='BAD' and accept(r)))
        counts=Counter(r[state] for r in group)
        positives=[r for r in group if r['physical_contact_at_exposure']]
        stats.append(dict(sequence=seq,branch=branch,method=method,policy=pol,exposures=len(group),
            good_candidates=len(good),bad_candidates=len(bad),unevaluable_or_no_candidate=len(group)-len(good)-len(bad),
            accepted=counts['VALID'],rejected=counts['REJECTED'],unknown=counts['UNKNOWN']+counts['UNCERTAIN'],
            good_accepted=good_accept,bad_accepted=bad_accept,bad_accepted_rate=divide(bad_accept,len(bad)),
            bad_risk_given_accept=divide(bad_accept,counts['VALID']),good_retention=divide(good_accept,len(good)),
            good_rejected=len(rejected_good),good_unknown=len(unknown_good),good_rejected_duration_s=round(sum(r['held_span_s'] for r in rejected_good),12),
            good_unknown_duration_s=round(sum(r['held_span_s'] for r in unknown_good),12),
            good_total_withheld=len(rejected_good)+len(unknown_good),
            good_total_withheld_duration_s=round(sum(r['held_span_s'] for r in rejected_good+unknown_good),12),
            longest_bad_accept_s=round(max((sum(r['held_span_s'] for r in g) for g in accepted_bad_runs),default=0),12),
            first_bad_frame=first_bad['frame_id'] if first_bad else None, first_reject_in_initial_bad_run_frame=first_reject['frame_id'] if first_reject else None,
            first_reject_in_initial_bad_run_delay_s=first_reject['delivery_time_s']-first_bad['delivery_time_s'] if first_reject else None,
            first_withheld_in_initial_bad_run_delay_s=first_withheld['delivery_time_s']-first_bad['delivery_time_s'] if first_withheld else None,
            recovered_accepted_good_frame=reacquire['frame_id'] if reacquire else None,recovered_accepted_good_sim_s=reacquire['source_time_s'] if reacquire else None,
            contact_frames=len(positives),contact_frames_accepted=sum(map(accept,positives)),
            contact_good_frames_accepted=sum(accept(r) and r['quality_label']=='GOOD' for r in positives)))
    return stats


def score(versions,manifests,gate_dir,out):
    out.mkdir(parents=True)
    log=gate_dir/'q2_decisions.jsonl'
    seal=json_obj(gate_dir/'q2_prediction_seal.json')
    require(seal['status']=='PASS' and seal['supervision_loaded'] is False and seal['decisions_sha256']==digest(log),
            'Q2 predictions not sealed')
    reader=SealedParents(versions)
    labels=truth_metadata(reader)
    tails={}
    for path in manifests.glob('*__*.json'):
        seq=json_obj(path)['metadata']
        tails[seq['sequence'],seq['observation_branch']]=seq['terminal_time_s']
    groups=defaultdict(list)
    for r in jsonl(log):
        seq,branch,method,fid=[r[k] for k in ('sequence','observation_branch','method','frame_id')]
        t=labels[seq,branch,method,fid]
        scores=score_mask(versions,r['candidate_mask'],t['truth'])
        if t['iou'] is not None:
            require(abs(scores['iou']-t['iou'])<=1e-12,'Mismatch to sealed reference score')
        require((scores['iou'] is None) == (t['iou'] is None) and (scores['iou'] is None or t['truth_evaluable']), 'Unexpected scored truth')
        groups[seq,branch,method].append({
            **{k:r[k] for k in ('sequence','observation_branch','method','frame_id','frame_uid','source_step','source_time_s',
                              'delivery_step','delivery_time_s','last_detector_anchor_age_s','q1_reason','q0_state','q_age_state','q1_state','q2_raw_status','q2_state',
                              'all_reject_state','q2_visual_available','q2_is_new_observation','anchor_newly_delivered','evidence_kind')},
            'q2_features_json':json.dumps(r['q2_features'],separators=(',',':'),allow_nan=False),
            **{f'q2_{k}':r['q2_features'].get(k) for k in ('supported_target_fraction','supported_context_fraction',
                                                         'unassigned_fraction','reason','anchor_status')},
            'rgb_path':r['rgb']['path'],'rgb_sha256':r['rgb']['sha256'],'candidate_path':(r['candidate_mask'] or {}).get('path'),
            'candidate_sha256':(r['candidate_mask'] or {}).get('sha256'),'truth_path':(t['truth'] or {}).get('path'),
            'truth_sha256':(t['truth'] or {}).get('sha256'),
            'physical_contact_at_exposure':t['contact'],'fov_truncated':t['clip'],'fov_coverage':t['fov_coverage'], 'truth_evaluable':t['truth_evaluable'],
            **scores, 'quality_label':('GOOD' if scores['iou']>=DIAGNOSTIC_IOU else 'BAD') if scores['iou'] is not None else None,
            'held_span_s':t.get('held_span_s'),
        })
    stats=[]; exposures=[]
    for (seq,branch,method),group in groups.items():
        for i,r in enumerate(group):
            if r['held_span_s'] is None:
                end=group[i+1]['delivery_time_s'] if i+1<len(group) else tails[seq,branch]
                r['held_span_s']=max(0,end-r['delivery_time_s'])
        stats.extend(statistics(group,seq,branch,method))
        exposures.extend(group)
    require(len(exposures)==seal['scored_rows'],'Q2 output rows differ from sealed receipt')
    table(out/'regression_exposure_results.csv',exposures)
    table(out/'regression_gate_metrics.csv',stats)
    intervals=verify_coobs(reader,groups)
    if intervals:
        table(out/'regression_coobservation.csv',intervals)
    save(out/'regression_score_receipt.json',dict(status='PASS',detector_calls=0,new_mj_steps=0,
        score_io_u_threshold=DIAGNOSTIC_IOU,score_rows=len(exposures),comparison_groups=len(groups),gate_summary_rows=len(stats),
        only_seen_condition_regressions=True,archive_candidate_masks_changed=False,
        source_decisions_path=log.relative_to(manifests.parent.parent).as_posix(),
        source_decisions_sha256=digest(log),
        result_sha256={p.name:digest(p) for p in out.glob('*.csv')}, coobservation=intervals))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=['prepare','run','score'])
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--versions',type=Path)
    p.add_argument('--only',nargs='+')
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    versions=args.versions.resolve(strict=True) if args.versions else root.parent
    manifests=root/'configs/regression_observations'
    decisions=root/'results/regression_q2_decisions'
    if args.stage=='prepare':
        prep(versions,manifests,args.only)
    elif args.stage=='run':
        gates(root,versions,manifests,decisions,root/'configs/q2_region_support.json',args.only)
    else:
        score(versions,manifests,decisions,root/'results/regression_metrics')


if __name__=='__main__':
    main()
