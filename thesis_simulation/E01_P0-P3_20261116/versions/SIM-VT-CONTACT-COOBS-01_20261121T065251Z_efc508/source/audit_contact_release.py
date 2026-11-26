"""Read only the packaged SIM-VT-CONTACT-COOBS-01 records and recompute evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path


RAW = 'raw/contact_attempt_001'
SCORE = 'results/coobs'
METHODS = ('V1','V2')
DT = .002
MILESTONES = (
    'first_solver_finger_contact', 'first_guarded_pad_force', 'first_nonzero_tactile_delivery',
    'r0_contact_confirmed', 'stop_request', 'hold_takeover_write', 'first_held_feedback',
    'physical_stop_confirmed', 'contact_loss',
)


def require(condition,message):
    if not condition:
        raise ValueError(message)


def sha(path):
    with path.open('rb') as stream:
        h=hashlib.sha256()
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            h.update(chunk)
        return h.hexdigest()


def read(path,default=None):
    return json.loads(path.read_bytes()) if path.is_file() else default


def rows(path):
    if path.is_file():
        with path.open(encoding='utf-8') as f:
            for line in f:
                if line.strip():
                    yield json.loads(line)


def table(path):
    if path.is_file():
        with path.open(encoding='utf-8-sig',newline='') as f:
            return list(csv.DictReader(f))
    return []


def event_step(item):
    if item is None:
        return None
    return item.get('delivery_step',item.get('source_step'))


def observed(value):
    return value is True or value in ('True','true','1')


def shadow_totals(report, exposures, segments):
    identities={(int(row['frame_id']),row['method']) for row in exposures}
    require(len(identities)==len(exposures),'Duplicate exposure/method row')
    frameid={fid for fid,_ in identities}
    require(len(frameid)==report['formal_exposure_count'],'Formal exposure count differs from evaluation')
    result={}
    for method in METHODS:
        frame_rows=[r for r in exposures if r['method']==method]
        acceptable=[r for r in frame_rows if observed(r['verified_any_associated_decision'])]
        contact=[r for r in acceptable if observed(r['active_contact_at_exposure'])]
        classes=Counter(r['offline_q1_class'] for r in frame_rows)
        calculate={
            'online_exposures':sum(observed(r['online_candidate_any_associated_decision']) for r in frame_rows),
            'verified_exposures_any_source':len(acceptable),
            'verified_contact_sampled_exposures':len(contact),
            'q1_all_exposure_counts':dict(classes),
            'q1_good_denominator':sum(n for c,n in classes.items() if c.startswith('GOOD_')),
            'q1_bad_denominator':sum(n for c,n in classes.items() if c.startswith('BAD_')),
            'first_last_qualified_exposure_span_s':round(float(contact[-1]['simulation_time_s'])
                -float(contact[0]['simulation_time_s']),12) if contact else 0.,
        }
        verified=[x for x in segments if x['method']==method and x['kind']=='offline_verified']
        measured=[float(r['duration_s']) for r in verified]
        calculate.update(offline_verified_total_s=round(sum(measured),12),
                         longest_offline_verified_s=max(measured,default=0.))
        expected=report['per_method'].get(method)
        if expected:
            for key,value in calculate.items():
                require(expected[key]==value, f'Summary {method} differs for {key}: {value!r}')
        require(all(r['mask_iou']!='' and float(r['mask_iou'])>=.5 for r in acceptable),
                'Verified exposure lacks valid native-mask IoU')
        result[method]=calculate
    return result


def verify_event_chains(events, representative):
    trace=representative.get('trajectory',{})
    delivery=representative.get('deliveries',{})
    stop=representative.get('stop',{})
    for key in MILESTONES:
        entry=events.get(key)
        matches=trace if key in MILESTONES[:2] else delivery if key==MILESTONES[2] else stop
        if entry:
            step=event_step(entry)
            require(step in matches,f'Missing selected milestone raw row: {key} {step}')
    def event(name,expected):
        entry=events.get(name)
        if entry:
            same=stop.get(event_step(entry),[])
            require(any(item.get('event')==expected and item==entry for item in same),
                    'STOP milestone differs from raw event: '+name)
    for label,expected in (
        ('r0_contact_confirmed','r0_contact_confirmed'),('stop_request','stop_request_origin'),
        ('hold_takeover_write','hold_reference_written'),('first_held_feedback','hold_feedback_confirmed'),
        ('physical_stop_confirmed','physical_stop_confirmed'),('contact_loss','contact_lost_after_latch'),
    ):
        event(label,expected)
    nonzero=events.get('first_nonzero_tactile_delivery')
    if nonzero:
        raw=delivery[event_step(nonzero)]
        require(nonzero==raw and raw['response_class']=='valid_nonzero','First effective tactile packet mismatch')
        require(raw['source_step']<=raw['delivery_step'],'First valid tactile packet came from future')
    return {key:event_step(events.get(key)) for key in MILESTONES}


def index_decision_excerpt(files):
    result={}
    for name,file in files.items():
        if name=='stop':
            out={}
            for x in rows(file):
                out.setdefault(x['source_step'],[]).append(x)
        else:
            out={x['source_step']:x for x in rows(file)}
        result[name]=out
    return result


def full(root):
    raw=root/RAW
    path=raw/'trajectory.jsonl'
    worker=read(raw/'observation_result.json',{})
    protocol=read(root/'configs/protocol.json')
    events=read(root/SCORE/'events_timeline.json',{})
    report=read(root/SCORE/'coobservation_summary.json')
    require(report is not None and protocol is not None,'Protocol or sealed coobservation report missing')
    plan=read(root/'plans/approach/native_admission.json',{})
    terminals=[]
    rows_count=0
    for frame in rows(path):
        step=frame['source_step']
        clock=frame['simulation_time_s']
        require(len(frame['qpos'])==15 and len(frame['qvel'])==14 and len(frame['ctrl'])==8,
                'Frozen scene state dimensions differ')
        if terminals:
            previous,last_clock=terminals[-1]
            require(step==previous+1 and abs(clock-last_clock-DT)<1e-9,'Physics step stream changed')
        terminals=[(step,clock)]
        rows_count+=1
    new_steps=worker.get('real_mj_step_calls',worker.get('new_mj_steps',0))
    writes=worker.get('ctrl_write_calls',0)
    require(0<=new_steps<=writes and rows_count<=new_steps+1, 'Actual call counters differ')
    require(rows_count==report['raw_physical_boundary_count'],'Physical boundary count differs')
    if worker.get('complete_admitted_sequence') is True:
        require(rows_count==new_steps+1,'Completed physical boundaries are incomplete')
    vision=list(rows(raw/'vision/frames.jsonl'))
    exposed=[r for r in vision if r['formal_run_exposure'] and r['consumer_completed']]
    require(len(exposed)==report['formal_exposure_count'],'Actual complete image counter differs')
    gate=read(raw/'formal_first_anchor_gate.json',{})
    if worker and new_steps:
        require(gate.get('status')=='PASS' and gate.get('before_any_reference_or_step') is True,
                'Active integration has no fresh qualified formal first anchor')
    selected_steps={event_step(v) for k,v in events.items() if k in MILESTONES and v}
    representative={
        'trajectory':{r['source_step']:r for r in rows(path) if r['source_step'] in selected_steps},
        'deliveries':{r['source_step']:r for r in rows(raw/'tactile/abstract_deliveries.jsonl')
                      if r['source_step'] in selected_steps},
        'stop':index_decision_excerpt({'stop':raw/'decisions/stop_receipts.jsonl'})['stop'],
    }
    milestones=verify_event_chains(events,representative)
    exposures=table(root/SCORE/'exposure_evaluation.csv')
    segments=table(root/SCORE/'coobservation_segments.csv')
    scores=shadow_totals(report,exposures,segments)
    return dict(status='CONTACT_FULL_ARCHIVE_READBACK_PASS',worker_status=worker.get('status'),
                actual_physical_trials=int(new_steps>0),new_mj_steps=new_steps,control_writes=writes,
                observed_physics_boundaries=rows_count,terminal_source_step=terminals[-1][0] if terminals else None,
                formal_exposures=report['formal_exposure_count'],
                tactile_deliveries=report['nominal_delivered_abstract_samples'],
                nonzero_tactile=report['nonzero_delivered_abstract_samples'],milestone_steps=milestones,
                contact_sampled_exposures=report['contact_sampled_exposure_count'],coobservation_status=report['status'],
                native_plan_status=plan.get('status'),new_independent_initializations=0,
                methods=scores,exposure_rows=len(exposures),segment_rows=len(segments),formal_m0_m6='HOLD',
                experiment_rerun=False)


def chat(root):
    source_index=table(root/'来源对应表.csv')
    require(source_index,'Missing small-to-full artifact map')
    for row in source_index:
        local=root/row['small_path']
        require(local.is_file() and sha(local)==row['small_sha256'],'Small artifact differs from map')
        if row['relation']=='VERBATIM':
            require(row['small_sha256']==row['full_sha256'],'Verbatim provenance mismatch')
    manifest=read(root/'审阅包范围.json')
    events=read(root/SCORE/'events_timeline.json',{})
    report=read(root/SCORE/'coobservation_summary.json')
    log_selection=index_decision_excerpt({
        'trajectory':root/'review/raw_windows/trajectory.jsonl','deliveries':root/'review/raw_windows/abstract_deliveries.jsonl',
        'stop':root/'review/raw_windows/stop_receipts.jsonl',
    })
    milestones=verify_event_chains(events,log_selection)
    table_rows=table(root/SCORE/'exposure_evaluation.csv')
    segments=table(root/SCORE/'coobservation_segments.csv')
    worker=read(root/RAW/'observation_result.json',{})
    scores=shadow_totals(report,table_rows,segments)
    return dict(status='CONTACT_CHAT_REVIEW_READBACK_PASS',new_mj_steps=worker.get('real_mj_step_calls',worker.get('new_mj_steps',0)),
                control_writes=worker.get('ctrl_write_calls',0),coobservation_status=report['status'],
                formal_exposures=report['formal_exposure_count'],exposure_rows=len(table_rows),segment_rows=len(segments),
                contact_sampled_exposures=report['contact_sampled_exposure_count'],milestone_steps=milestones,
                nonzero_tactile=report['nonzero_delivered_abstract_samples'],methods=scores,
                full_archive_matches_required_on_build=True, mapped_files=len(source_index),
                source_trial=manifest['trial'],experiment_rerun=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',required=True,type=Path)
    p.add_argument('--mode',choices=('full','chat'),default='full')
    a=p.parse_args()
    print(json.dumps((full if a.mode=='full' else chat)(a.root.resolve()),ensure_ascii=False,indent=2))
