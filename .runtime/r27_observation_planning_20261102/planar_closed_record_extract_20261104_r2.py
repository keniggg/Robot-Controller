"""One complete closed-bag scan; pure bytes, no ROS/device queries."""
from pathlib import Path
from collections import Counter, deque
import gzip, hashlib, importlib.util, io, json, os, re, resource, struct, sys, time

W=Path(__file__).resolve().parents[2]
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M=B/'maintenance/r27_observation_planning_20261102'
P=M/'planar_target_attempt_20261104_r2'
R=B/'grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3'
OUT=P/'closed_record_analysis_r1'
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()
def ref(path):return dict(path=str(path.resolve()),sha256=sha(path))
def save(path,value):
    storage.validate(path,expected=binding)
    raw=(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
    with path.open('xb') as stream:stream.write(raw);stream.flush();os.fsync(stream.fileno())
    assert path.read_bytes()==raw
    return ref(path)

began=time.monotonic()
manifest_ref=ref(R/'manifest.json');manifest=json.loads((R/'manifest.json').read_bytes())
assert manifest['state']=='complete' and manifest['recorder_closed'] is True
storage=select('ssd');binding=storage.validate(P,expected=manifest['metadata']['storage'])
OUT.mkdir(exist_ok=False)
verified=[]
for item in manifest['files']:
    p=R/item['path'];assert p.stat().st_size==item['size_bytes'] and sha(p)==item['sha256'],item['path']
    verified.append(dict(path=item['path'],size_bytes=item['size_bytes'],sha256=item['sha256']))
bag=R/'keyframes.bag';bag_ref=dict(path=str(bag),sha256=next(x['sha256'] for x in verified if x['path']=='keyframes.bag'))
before=bag.stat()
reader_path=M/'timing_fix_independent_review_20261103_r1/audit_recorded_attempt_r4.py'
reader_ref=ref(reader_path)
spec=importlib.util.spec_from_file_location('_planar_audit_bytes_reader',reader_path)
reader=importlib.util.module_from_spec(spec)
exec(compile(reader_path.read_bytes(),str(reader_path),'exec'),reader.__dict__)

def decode(raw,definition):
    q=reader.Reader(raw);answer={}
    primitives={'bool':'B','uint8':'B','int8':'b','uint16':'H','int16':'h','uint32':'I','int32':'i','uint64':'Q','int64':'q','float32':'f','float64':'d'}
    def scalar(kind):
        if kind in ('std_msgs/Header','Header'):return q.header()
        if kind=='string':return q.string()
        if kind in ('time','duration'):return q.stamp()
        value=q.number(primitives[kind]);return bool(value) if kind=='bool' else value
    for line in definition.split('===',1)[0].splitlines():
        line=line.split('#',1)[0].strip()
        if not line or '=' in line:continue
        kind,name=line.split()
        array=re.fullmatch(r'(.+)\[([0-9]*)\]',kind)
        if array:
            count=int(array[2]) if array[2] else q.number('I')
            value=[scalar(array[1]) for _ in range(count)]
        else:value=scalar(kind)
        answer[name]=value
    q.done();return answer

connections={};counts=Counter();goals=[];results=[];tasks=[];events=[];logs=[]
typed={};sdk={};delays={};chunks=0
typed_all_path=OUT/'all_typed_messages.jsonl.gz'
typed_stream=gzip.GzipFile(filename=str(typed_all_path),mode='xb',mtime=0)
sdk_topics={'/alicia_d/sdk_command','/alicia_d/accepted_joint_states','/alicia_d/control_reference'}
def connection(header,data):
    f=reader.fields(data);identifier=struct.unpack('<I',header['conn'])[0]
    connections[identifier]=dict(topic=header['topic'].decode(),type=f['type'].decode(),md5sum=f['md5sum'].decode(),
        message_definition=f['message_definition'].decode(),callerid=f.get('callerid',b'').decode(),callerid_available='callerid' in f)

with bag.open('rb') as stream:
    assert stream.readline()==b'#ROSBAG V2.0\n'
    for header,data in reader.records(stream):
        if header['op'][0]==7:connection(header,data)
        if header['op'][0]!=5:continue
        assert header['compression']==b'lz4'
        data=reader.lz4.frame.decompress(data);assert len(data)==struct.unpack('<I',header['size'])[0];chunks+=1
        for h,raw in reader.records(io.BytesIO(data)):
            if h['op'][0]==7:connection(h,raw);continue
            if h['op'][0]!=2:continue
            conn=connections[struct.unpack('<I',h['conn'])[0]];topic=conn['topic'];kind=conn['type'];counts[topic]+=1
            sec,nsec=struct.unpack('<II',h['time']);stamp=sec*1000000000+nsec
            if kind in ('control_msgs/FollowJointTrajectoryActionGoal','control_msgs/FollowJointTrajectoryActionResult'):
                item=dict(topic=topic,bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest())
                if kind.endswith('ActionGoal'):goals.append(dict(item,message=reader.trajectory_goal(raw)))
                else:results.append(dict(item,message=reader.trajectory_result(raw)))
            elif kind=='alicia_flexible_grasp_supervisor/GraspState':
                tasks.append(dict(topic=topic,bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest(),message=decode(raw,conn['message_definition'])))
            elif kind=='alicia_d_driver/PhysicalReferenceState':
                message=decode(raw,conn['message_definition']);item=dict(bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest(),message=message)
                state=typed.setdefault(topic,dict(count=0,first=item,last=item,phase_code_counts=Counter(),epochs=set(),sequences=set(),nonempty_binding_count=0,tail=deque(maxlen=5),transitions=[]))
                state['count']+=1;state['last']=item;state['tail'].append(item)
                typed_stream.write((json.dumps(dict(item,topic=topic),ensure_ascii=False,sort_keys=True,allow_nan=False)+'\n').encode())
                identity={k:message[k] for k in ('evidence_valid','pending_complete','stationary','manual_reference','phase','code','binding_id','previous_binding_id','owner_token','goal_token','episode_id','action_goal_id','action_goal_stamp_ns','action_transport_sequence','epoch_ns','selection_generation','request_sequence','last_command_sequence','plan_sha256','model_sha256','proof_sha256','physical_trajectory_sha256','wire_trajectory_sha256','prepared_ns','deadline_ns','episode_deadline_ns','goal_observed','goal_terminal','goal_status','goal_error_code','output_gated')}
                changes=state['transitions']
                if changes and changes[-1]['identity']==identity:changes[-1]['last']=item;changes[-1]['count']+=1
                else:changes.append(dict(identity=identity,first=item,last=item,count=1))
                state['phase_code_counts'][str(message['phase'])+':'+message['code']]+=1
                state['epochs'].add(message['epoch_ns']);state['sequences'].add(message['action_transport_sequence'])
                state['nonempty_binding_count']+=bool(message['binding_id'] or message['owner_token'] or message['goal_token'])
            elif topic in sdk_topics and kind=='sensor_msgs/JointState':
                message=decode(raw,conn['message_definition']);item=dict(bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest(),message=message)
                sdk.setdefault(topic,deque(maxlen=40)).append(item)
                delays.setdefault(topic,[]).append(dict(stamp_ns=message['header']['stamp_ns'],bag_stamp_ns=stamp,recorded_delay_sec=(stamp-message['header']['stamp_ns'])*1e-9))
            elif topic=='/grasp/task_event':
                q=reader.Reader(raw);value=q.string();q.done()
                try:value=json.loads(value)
                except ValueError:pass
                events.append(dict(topic=topic,bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest(),message=value))
            elif topic=='/rosout_agg':
                q=reader.Reader(raw);hd=q.header();level=q.number('B');name=q.string();text=q.string();filename=q.string();function=q.string();line=q.number('I');topics=q.array(q.string);q.done()
                if name in ('/grasp_mode_router','/remote_grasp6d_node','/motion_gateway','/grasp_task_node','/alicia_d_driver_node','/bessica_d_hw_interface') and any(word in text for word in ('pipeline:','request_id','grasp mode ','Gateway:','No solution found','[plan_gate]','physical','PHYSICAL','reference','Reference','handoff','pregrasp','observation','Observation','sync','trajectory','contact','Contact','COMMIT')):
                    logs.append(dict(bag_stamp_ns=stamp,serialized_sha256=hashlib.sha256(raw).hexdigest(),header=hd,node=name,text=text,filename=filename,function=function,line=line))

typed_stream.close()
assert all(sum(x['count'] for x in v['transitions'])==v['count'] for v in typed.values())
after=bag.stat();assert (before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns)==(after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns)
assert ref(R/'manifest.json')==manifest_ref and ref(reader_path)==reader_ref
auth=json.loads((R/'authorization.json').read_bytes());outcome=json.loads((R/'recorder_outcome.json').read_bytes())
command=json.loads((R/'command_result.json').read_bytes())
refs={name:ref(R/name) for name in ('authorization.json','recorder_outcome.json','command_result.json','runner.log','result_summary.json')}
base=dict(source_manifest=manifest_ref,source_bag=bag_ref,source_record_unchanged=True,record=str(R),storage_binding=binding,
    extraction_source=ref(Path(__file__)),reader_source=reader_ref,complete_message_scan=True,validated_lz4_chunk_count=chunks,
    full_message_count=sum(counts.values()),runtime_queries=False,ROS_modules_imported=False,current_readiness_claimed=False)
for state in typed.values():
    state['phase_code_counts']=dict(state['phase_code_counts']);state['epochs']=sorted(state['epochs']);state['sequences']=sorted(state['sequences']);state['tail']=list(state['tail'])
observations_ref=save(OUT/'task_typed_sdk_observations.json',dict(base,all_typed_messages=ref(typed_all_path),task_states=tasks,task_events=events,typed=typed,sdk_tail={k:list(v) for k,v in sdk.items()},
    source_connections=[dict((k,v) for k,v in c.items() if k!='message_definition') for c in connections.values()],selected_planning_logs=logs,
    transport_limitation='Missing archived callerid is retained as unavailable; delayed record timestamps include transport/recorder scheduling, not camera exposure latency.'))
delays_ref=save(OUT/'sdk_recorded_delays.json',dict(base,topics=delays))
action_counts={topic:counts[topic] for topic in ('/alicia_controller/follow_joint_trajectory/goal','/alicia_controller/follow_joint_trajectory/result','/hand_controller/follow_joint_trajectory/goal','/hand_controller/follow_joint_trajectory/result')}
audit=dict(base,passed=True,verified_manifest_files=verified,evidence=refs,manifest_result=manifest['result'],failure_reason=manifest.get('failure_reason'),
    recorder_closed=True,recording_interrupted=outcome.get('interrupted'),runner_returncode=auth.get('runner_returncode'),manual_return_verified=auth.get('manual_return_verified'),
    action_counts=action_counts,action_goals=goals,action_results=results,recorded_topic_counts=dict(counts),
    physical_grasp_verified=False,new_active_task_messages=sum(m['message']['active'] for m in tasks),observations=observations_ref,sdk_recorded_delays=delays_ref,
    elapsed_sec=time.monotonic()-began,peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,cpu_affinity=sorted(os.sched_getaffinity(0)))
receipt=save(OUT/'closed_record_action_audit.json',audit)
print(json.dumps(dict(result=receipt,action_counts=action_counts,manifest=manifest_ref,bag=bag_ref,result_state=manifest['result'],failure_reason=manifest.get('failure_reason'),elapsed_sec=audit['elapsed_sec']),ensure_ascii=False),flush=True)
