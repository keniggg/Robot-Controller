"""Read four sealed online runs. Write separate public observations and evaluation-only labels."""
import csv, gzip, hashlib, io, json
from collections import Counter, defaultdict
from contextlib import ExitStack
from pathlib import Path

OUT = Path(__file__).resolve().parent
VERSIONS = OUT.parent.parent
NAMES = ['SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508','SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9','SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526','SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877']
RUN = Path('raw/contact_attempt_001')
OBS = OUT / 'observations'
SUP = OUT / 'independent_evaluation_only'
for d in [OBS, SUP]: d.mkdir(exist_ok=True)
def dump(name,value):
    (OUT/name).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
def hashfile(p):
    dig = hashlib.sha256()
    with p.open('rb') as s:
        for block in iter(lambda:s.read(2**20),b''):dig.update(block)
    return dig.hexdigest()
def jsonl(p):
    with p.open() as s:
        for line in s:yield json.loads(line)
def compressed(stack,dest,columns):
    target = stack.enter_context(dest.open('wb'))
    gz = stack.enter_context(gzip.GzipFile(filename='',fileobj=target,mode='wb',mtime=0,compresslevel=5))
    out = stack.enter_context(io.TextIOWrapper(gz,encoding='utf-8',newline=''))
    w=csv.writer(out);w.writerow(columns.split());return w.writerow
def fields(d,keys):
    return [d.get(k) for k in keys.split()]
def first(d,*keys):
    return next((d[k] for k in keys if d.get(k) not in (None,'')),None)
refs=[];stats=[];groups=[];hash_lookup=Counter();missing=Counter()
def checkfile(p,reg,rel):
    actual=hashfile(p/rel);expected=reg.get(str(rel)); assert actual==expected,(rel,actual,expected)
    refs.append({'version':p.name,'file':str(rel),'sha256':actual})
def blob(reg,relative,declared):
    if not relative or not declared:
        hash_lookup['reference_unavailable']+=1;return
    if reg.get(str(relative))!=declared:raise ValueError((relative,declared,reg.get(str(relative))))
    hash_lookup['manifest_matches']+=1
with ExitStack() as stack:
    fr=compressed(stack,OBS/'exposures.csv.gz','run_id frame_uid frame_id source_step sim_s exposure_start_ns exposure_end_ns persist_ns detector_scheduled detector_status accepted_anchor delivery_step delivery_sim_s publish_ns receive_ns use_ns wall_clock synchronization rgb_rel rgb_sha256 depth_rel depth_sha256')
    vi=compressed(stack,OBS/'visual_quality.csv.gz','run_id frame_uid method evidence_kind anchor_frame_id q1_state q1_reason q2_state q2_reason tracker_mask_rel tracker_mask_sha256 m0_mask_rel m0_mask_sha256 m3_mask_rel m3_mask_sha256 postgate_wall_verified')
    score=compressed(stack,SUP/'visual_scores.csv.gz','run_id frame_uid method supervision_available visible_mask_rel visible_mask_sha256 active_pad_at_exposure contact_mode old_tracker_iou m0_iou m3_iou m3_tp_px m3_fp_px m3_fn_px')
    ta=compressed(stack,OBS/'tactile.csv.gz','run_id attempt_key delivered_sample_id source_step sim_s source_ns acquired_ns status valid_left valid_right left right valid_nonzero delivery_step delivery_sim_s deliver_ns publish_ns receive_ns')
    de=compressed(stack,OBS/'decisions.csv.gz','run_id decision_id source_step sim_s wall_ns phase tactile_sample_id tactile_state usable_tactile valid_nonzero sample_step delivery_step tactile_use_ns')
    dv=compressed(stack,OBS/'decision_visual_refs.csv.gz','run_id decision_id method frame_uid available age_s source_step delivery_step processing_completed_ns publish_ns receive_ns use_ns q1 q2 evidence_kind sim_causal wall_receipt_causal')
    ps=compressed(stack,SUP/'contact_by_step.csv.gz','run_id source_step sim_s active_left active_right contact_label left_force_n right_force_n qualified_active_points actual_robot_target_contact')
    pu=compressed(stack,OBS/'robot_feedback.csv.gz','run_id source_step sim_s sampling_wall_ns actual_q1_rad actual_q2_rad actual_q3_rad actual_q4_rad actual_q5_rad actual_q6_rad actual_left_m actual_right_m')
    for name in NAMES:
        p=VERSIONS/name; run=p/RUN; reg={v[66:]:v[:64] for v in (p/'SHA256SUMS').read_text().splitlines()}
        sources=[RUN/'vision/frames.jsonl',RUN/'tactile/abstract_samples.jsonl',RUN/'tactile/abstract_deliveries.jsonl',RUN/'decisions/coobservation_candidate.jsonl',RUN/'trajectory.jsonl',Path('results/coobs/exposure_evaluation.csv'),Path('results/coobs/coobservation_summary.json')]
        for src in sources:checkfile(p,reg,src)
        c=Counter(); uids=set(); tactile_ids=set(); decision_ids=set(); rawframes={}
        for a in jsonl(run/'vision/frames.jsonl'):
            assert a['regular_sample'] and a['formal_run_exposure']; uid=a['frame_uid'];assert uid not in uids
            uids.add(uid);rawframes[uid]=a['source_step'];rn=a['run_id']
            rgb=RUN/'vision'/a['rgb_path']; dep=RUN/'vision'/a['depth_path'];blob(reg,rgb,a['rgb_sha256']);blob(reg,dep,a['depth_sha256'])
            fr([rn,uid,*fields(a,'frame_id source_step source_time_s capture_started_ns capture_complete_ns rgbd_persisted_ns detection_scheduled detection_status accepted_detector_anchor delivery_step delivery_time_s published_ns received_ns used_ns clock_domain synchronization'),str(rgb),a['rgb_sha256'],str(dep),a['depth_sha256']]);c['unique_exposures']+=1
        summed=set()
        for a in csv.DictReader((p/'results/coobs/exposure_evaluation.csv').open()):
            uid=a['frame_uid']; method=a['method'];assert uid in uids and (uid,method) not in summed
            summed.add((uid,method));is_m3= 'm3_q2_state' in a
            visible=first(a,'visibility_mask_path','supervision_visible_mask_path'); vsha=first(a,'visibility_mask_sha256','supervision_visible_mask_sha256');blob(reg,visible,vsha)
            maskfields=[]
            for key in ['mask','m0_mask','m3_mask']:
                z=a.get(key+'_path'); z=str(RUN/'vision'/z) if z and is_m3 else z
                h=a.get(key+'_sha256'); blob(reg,z,h);maskfields.extend([z,h])
            q1=first(a,'m3_q1_state','q1_state');q2=a.get('m3_q2_state')
            vi([rn,uid,method,*fields(a,'evidence_kind anchor_frame_id'),q1,first(a,'m3_q1_reason','q1_reason'),q2,a.get('m3_q2_reason'),*maskfields,a.get('postgate_result_receipt_verified')])
            score([rn,uid,method,first(a,'truth_available','truth_evaluable'),visible,vsha,a.get('active_contact_at_exposure'),a.get('contact_mode_at_exposure'),*fields(a,'mask_iou m0_iou m3_iou m3_tp_px m3_fp_px m3_fn_px')])
            if method=='V1':
                c['q1_present']+=bool(q1);c['q2_present']+=bool(q2);c['q2_UNKNOWN']+=q2=='UNKNOWN';c['m3_scored']+=bool(a.get('m3_iou'));c['visible_mask_linked']+=bool(visible);c['contact_exposures']+=a.get('active_contact_at_exposure','').lower()=='true'
        assert len(summed)==2*len(uids)
        delivered={a['source_step']:a for a in jsonl(run/'tactile/abstract_deliveries.jsonl')}
        for a in jsonl(run/'tactile/abstract_samples.jsonl'):
            step=a['source_step'];b=delivered.pop(step,{});sid=b.get('sample_id')
            valid_nonzero=None
            if b:
                assert sid not in tactile_ids and a['source_monotonic_ns']<=b['receive_monotonic_ns'];tactile_ids.add(sid)
                valid_nonzero=b['response_class']=='valid_nonzero';c['nonzero_samples']+=valid_nonzero
            ta([rn,f'{rn}:attempt:{step}',sid,step,*fields(a,'source_time_s source_monotonic_ns acquisition_finished_monotonic_ns attempt_status valid_left valid_right left right'),valid_nonzero,*fields(b,'delivery_step delivery_time_s delivery_monotonic_ns publish_monotonic_ns receive_monotonic_ns')]);c['sample_attempts']+=1
        assert not delivered;c['delivered_samples']=len(tactile_ids)
        for a in jsonl(run/'decisions/coobservation_candidate.jsonl'):
            idx=a['decision_index'];assert idx not in decision_ids;decision_ids.add(idx);t=a['sensed_tactile'];w=a['monotonic_ns'];sid=t.get('sample_id')
            if sid:assert sid in tactile_ids and t['sample_step']<=t['delivery_step']<=a['source_step'] and t['used_monotonic_ns']<=w
            de([rn,idx,*fields(a,'source_step simulation_time_s monotonic_ns phase'),sid,*fields(t,'contact_state usable valid_nonzero sample_step delivery_step used_monotonic_ns')])
            c['decisions']+=1
            for method,v in a['visual'].items():
                uid=v.get('frame_uid'); sim_ok=wall_ok=None
                if uid:
                    assert uid in uids and rawframes[uid]==v['source_step']
                    sim_ok=v['source_step']<=v['delivery_step']<=a['source_step']
                    pts=fields(v,'processing_completed_ns publish_ns receive_ns used_ns')+[w]
                    if all(t is not None for t in pts):wall_ok=pts==sorted(pts)
                    if not sim_ok or wall_ok is False:c['causal_violations']+=1
                    if wall_ok is None:c['unverified_wall_visual_references']+=1
                dv([rn,idx,method,uid,*fields(v,'available age_s source_step delivery_step processing_completed_ns publish_ns receive_ns used_ns q1_state q2_state evidence_kind'),sim_ok,wall_ok])
        lineage=None; contactcounts=Counter()
        for x in jsonl(run/'trajectory.jsonl'):
            if lineage is None:
                lineage={k:x.get(k) for k in ['run_id','physical_source_group_id','source_group_id','initialization_group_id','object_instance_id','parent_snapshot_id','rollout_id','model_sha256']}
                lineage['group_block']=x.get('physical_source_group_id') or x['source_group_id'];lineage['version']=name;lineage['partition']='development_seen'
                groups.append(lineage)
            rows=[pt for pt in x['strict_pad_contacts'] if pt['active_force_contact'] and pt['pad_region_qualified']]
            active={pt['finger_side'] for pt in rows};left='left' in active;right='right' in active
            assert active<={'left','right'}; label='bilateral' if left and right else 'left_only' if left else 'right_only' if right else 'none'
            force=lambda side:sum(pt['normal_force_n'] for pt in rows if pt['finger_side']==side)
            ps([rn,x['source_step'],x['simulation_time_s'],left,right,label,force('left'),force('right'),len(rows),x['actual_robot_target_contact']]);contactcounts[label]+=1
            keys=[f'Joint{j}' for j in range(1,7)]+['left_finger','right_finger']
            pu([rn,x['source_step'],x['simulation_time_s'],x['monotonic_ns'],*[x['robot_named_qpos'][k] for k in keys]])
        c['physical_state_rows']=sum(contactcounts.values())
        stats.append({'version':name,'run_id':rn,**c,'label_counts':dict(contactcounts)})
        print(name,dict(c),flush=True)
dump('source_files.json',refs);dump('group_registry.json',groups);dump('coverage.json',{'runs':stats,'historical_evidence_only':True,'blob_identity_comparison':dict(hash_lookup),'binary_comparison':'Each referenced non-empty blob SHA was compared to its parent SHA256SUMS. Actual stream/table input bytes were rehashed. RGB-D and per-pixel mask payloads were not reread in full.','new_runs':0})
