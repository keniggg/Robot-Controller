"""Source-bound R2 resource phases and complete typed-message reduction."""
from pathlib import Path
from collections import Counter
import ast,gzip,hashlib,json,os,re,sys,time
W=Path(__file__).resolve().parents[2]
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M=B/'maintenance/r27_observation_planning_20261102'
P=M/'planar_target_attempt_20261104_r2';OUT=P/'closed_record_analysis_r1'
R=B/'grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3'
S=B/'ros_log/full_latest_r27_timing_manual_20261103_r1/planar_target_actual_resources_20261104_r2'
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
def ref(p):return dict(path=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def read(p):return json.loads(p.read_bytes())
def save(path,value):
    storage.validate(path,expected=binding)
    raw=(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
    with path.open('xb') as stream:stream.write(raw);stream.flush();os.fsync(stream.fileno())
    assert path.read_bytes()==raw
    return ref(path)

began=time.monotonic();audit=read(OUT/'closed_record_action_audit.json')
assert ref(OUT/'closed_record_action_audit.json')['sha256']=='fabbfb6fa8c8793c57290dc3ba88526761ae6dc2931f90d45f3e3b360d2dffed'
manifest=read(S/'manifest.json');completion=read(S/'completion.json')
storage=select('ssd');binding=storage.validate(OUT,expected=manifest['storage_binding'])
samples_ref=ref(S/'samples.jsonl');rows=[json.loads(line) for line in (S/'samples.jsonl').read_text().splitlines()]
assert len(rows)==completion['samples']==154 and completion['stop_reason']=='stop_file'
assert all(row['index']==i and all(v['valid'] for v in row['processes'].values()) for i,row in enumerate(rows))
assert all(a['wall_ns']<b['wall_ns'] and a['monotonic_ns']<b['monotonic_ns'] for a,b in zip(rows,rows[1:]))
labels=list(rows[0]['processes']);assert len(labels)==17
auth=read(R/'authorization.json');observations=read(Path(audit['observations']['path']))
delays=read(Path(audit['sdk_recorded_delays']['path']))['topics']
source_review=read(M/'planar_target_attempt_20261104_r1/closed_record_analysis_r1/resource_phase_audit.json')
summary_source=Path(source_review['extraction_source']['path'])
assert ref(summary_source)==source_review['extraction_source']
tree=ast.parse(summary_source.read_bytes())
functions=[x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name in ('quantiles','summarize')]
assert len(functions)==2
exec(compile(ast.Module(body=functions,type_ignores=[]),str(summary_source),'exec'),globals())

typed_ref=observations['all_typed_messages'];assert ref(Path(typed_ref['path']))==typed_ref
contact_binding='3fc4e9f1c2384d9f85a0fa78f11dabf0';endpoints={};total=0
with gzip.open(typed_ref['path'],'rt') as stream:
    for line in stream:
        row=json.loads(line);topic=row['topic'];m=row['message'];stamp=m['header']['stamp_ns'];total+=1
        endpoint=endpoints.setdefault(topic,dict(messages=0,phase_code_counts=Counter(),runs=[],last=row,contact_messages=0,contact_phase_counts=Counter(),
            contact_goal_observed_count=0,contact_action_identity_count=0,contact_armed_or_executing_count=0,first_prepare_ns=None,first_commit_ns=None))
        endpoint['messages']+=1;endpoint['last']=row;endpoint['phase_code_counts'][str(m['phase'])+':'+m['code']]+=1
        key={k:m[k] for k in ('phase','code','binding_id','request_sequence','action_transport_sequence','epoch_ns','goal_observed','goal_terminal','action_goal_id','output_gated')}
        if endpoint['runs'] and endpoint['runs'][-1]['identity']==key:
            endpoint['runs'][-1]['count']+=1;endpoint['runs'][-1]['last']=row
        else:endpoint['runs'].append(dict(identity=key,count=1,first=row,last=row))
        if m['binding_id']==contact_binding:
            endpoint['contact_messages']+=1;endpoint['contact_phase_counts'][str(m['phase'])+':'+m['code']]+=1
            endpoint['contact_goal_observed_count']+=m['goal_observed']
            endpoint['contact_action_identity_count']+=bool(m['action_goal_id'] or m['action_goal_stamp_ns'])
            endpoint['contact_armed_or_executing_count']+=m['phase'] in (3,4)
            if m['phase']==1:endpoint['first_prepare_ns']=endpoint['first_prepare_ns'] or stamp
            if m['phase']==2:
                assert m['request_sequence']==22 and m['code']=='REFERENCE_COMMITTED_SAME_WIRE'
                endpoint['first_commit_ns']=endpoint['first_commit_ns'] or stamp
assert total==sum(x['count'] for x in observations['typed'].values())==14318
for topic,value in endpoints.items():
    assert value['messages']==observations['typed'][topic]['count']==sum(x['count'] for x in value['runs'])
    assert value['contact_goal_observed_count']==value['contact_action_identity_count']==value['contact_armed_or_executing_count']==0
    value['phase_code_counts']=dict(value['phase_code_counts']);value['contact_phase_counts']=dict(value['contact_phase_counts'])
prepare=min(x['first_prepare_ns'] for x in endpoints.values());commit=max(x['first_commit_ns'] for x in endpoints.values())
goal=audit['action_goals'][0];terminal=audit['action_results'][0]
assert len(audit['action_goals'])==len(audit['action_results'])==1
assert goal['message']['goal_id']==terminal['message']['goal_id'] and terminal['message']['status']==3 and terminal['message']['error_code']==0
assert goal['message']['header']['stamp_ns']<prepare and terminal['message']['header']['stamp_ns']<prepare
task=[x['message'] for x in observations['task_states']]
minimum=int(re.search(r'MODE_ATTEMPT .* minimum_stamp_ns=([0-9]+)',(R/'runner.log').read_text())[1])
current=[x for x in task if x['header']['stamp_ns']>=minimum]
assert current and current[-1]['active'] is False and current[-1]['state']=='FAILED'
assert not any(x['state'] in ('COMPLIANT_CLOSE','LIFT_OBJECT','SUCCESS','HOLDING') for x in current)
first_active=next(x['header']['stamp_ns'] for x in current if x['active'])
qualified=next(x['header']['stamp_ns'] for x in current if x['message'].startswith('qualified observation station;'))
rebound=next(x['header']['stamp_ns'] for x in current if x['message'].startswith('near-field 6D plan rebound:'))
failed=next(x['header']['stamp_ns'] for x in current if x['state']=='FAILED')
inactive=current[-1]['header']['stamp_ns'];end=auth['finished_ns']
typed_audit=save(OUT/'typed_contact_transition_audit.json',dict(schema=1,passed=True,record_audit=ref(OUT/'closed_record_action_audit.json'),
    full_typed_messages=typed_ref,typed_message_count=total,endpoints=endpoints,contact_binding=contact_binding,
    contact_prepare_first_ns=prepare,both_commit_observed_ns=commit,prepare_to_both_commit_sec=(commit-prepare)*1e-9,
    actual_observation_action_goal=goal,actual_observation_action_result=terminal,
    contact_arm_action_goal_count=0,hand_action_goal_count=0,physical_grasp_verified=False,
    limitation='Recorded state messages are finite observations. The complete bag contains no contact ARM action goal, ARMED/EXECUTING typed state or goal_observed. Bag tail is before manual-return completion; it is not current readiness.',
    extraction_source=ref(Path(__file__))))

events=[('preflight_and_previous_selection',rows[0]['wall_ns'],auth['selection']['stamp_ns'],'sampler start to exact generation4 cutoff'),
    ('generation4_selection_handoff',auth['selection']['stamp_ns'],minimum,'new selection cutoff to runner minimum'),
    ('new_target_perception_and_candidate_planning',minimum,first_active,'runner candidate request boundary to first new active GraspState; compute and waits'),
    ('observation_task_preflight',first_active,goal['message']['header']['stamp_ns'],'new active state to actual action envelope header'),
    ('observation_action_execution',goal['message']['header']['stamp_ns'],terminal['message']['header']['stamp_ns'],'matching actual action envelope and successful terminal headers'),
    ('observation_endpoint_settling_and_qualification',terminal['message']['header']['stamp_ns'],qualified,'successful observation action terminal to actual qualified observation GraspState'),
    ('near_field_preview_and_plan_wait',qualified,rebound,'qualified observation task state to near-field bound plan task state'),
    ('near_field_geometry_and_reference_preparation',rebound,prepare,'near-field bound plan to first actual typed PREPARED'),
    ('same_wire_reference_transaction',prepare,commit,'first PREPARED to COMMITTED seq22 observed at both endpoints; not an action trajectory'),
    ('near_field_proof_and_submit_rejection',commit,failed,'both typed COMMITs to actual failed GraspState; no contact action publication'),
    ('task_slot_release',failed,inactive,'first failure publication to inactive slot-release publication'),
    ('manual_return',inactive,end,'inactive task to independently verified manual-return completion'),
    ('post_return_wrapper_tail',end,completion['completed_wall_ns'],'manual-return completion to passive sampler completion')]
assert all(a<=b for _,a,b,_ in events)
phases=[summarize(*event) for event in events]
active_summary=summarize('whole_active_task',first_active,inactive,'first current active GraspState to first current inactive GraspState; includes planning/waits and observation action')
result=dict(schema=1,passed=True,created_ns=time.time_ns(),extraction_source=ref(Path(__file__)),pure_summary_source=ref(summary_source),
    record_audit=ref(OUT/'closed_record_action_audit.json'),typed_transition_audit=typed_audit,resource_manifest=ref(S/'manifest.json'),
    resource_samples=samples_ref,resource_completion=ref(S/'completion.json'),authorization=ref(R/'authorization.json'),runner_log=ref(R/'runner.log'),
    sampler_samples=len(rows),sampler_elapsed_sec=completion['elapsed_sec'],invalid_process_labels=completion['invalid_process_labels'],
    selection_generation=4,phases=phases,whole_active_task=active_summary,
    subsecond_transaction_cpu_not_inferred=True,limitations=source_review['limitations'][:4]+[
        'Subsecond transaction phase may contain no complete one-second rate interval; no CPU allocation is invented.',
        'Only the observation trajectory was published; task states named moving near-field do not prove an action goal.',
        'The recorder closes three seconds after inactive task, before the later manual-return finish. Its typed tail is not post-return state.',
        'Physical grip was not attempted or verified; same-wire reference COMMIT is a handoff, not grasp success.'],elapsed_sec=time.monotonic()-began)
assert ref(S/'samples.jsonl')==samples_ref
receipt=save(OUT/'resource_phase_audit.json',result)
print(json.dumps(dict(result=receipt,typed=typed_audit,active={k:active_summary[k] for k in ('event_window_sec','covered_rate_sec','mean_17_process_cpu_core_equivalents','host_busy_fraction_excluding_iowait')},phases=[dict(name=x['name'],seconds=x['event_window_sec'],cores=x['mean_17_process_cpu_core_equivalents']) for x in phases]),ensure_ascii=False),flush=True)
