"""Read a sealed rosbag file offline; no node initialization, service or publisher."""
import argparse
from collections import Counter
import gzip
import hashlib
import json
import os
from pathlib import Path
import time
import rosbag


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--record',required=True);p.add_argument('--receipts',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();rd=Path(a.record);out=Path(a.output);assert not out.exists()
    outcome=json.loads((rd/'recorder_outcome.json').read_text());assert outcome['bag_closed'] is True
    start=time.time();cpu=time.process_time()
    bagpath=rd/'keyframes.bag'; before=bagpath.stat();bagsha=digest(bagpath)
    samples=[]
    for path in Path(a.receipts).glob('sha256/*/*.json.gz'):
        raw=gzip.decompress(path.read_bytes());sha=hashlib.sha256(raw).hexdigest();assert sha==path.name.split('.')[0]
        d=json.loads(raw)
        if d['kind']=='contact_curve_failure':samples.append(dict(sha=sha,binding=d['binding'],sample=d['following_sample']))
    samples.sort(key=lambda x:x['sha'])
    topics=['/alicia_d/accepted_joint_states','/alicia_d/sdk_command','/alicia_d/control_reference',
        '/alicia_d/control_reference_epoch','/alicia_d/actuation_status','/grasp/state',
        '/alicia_controller/follow_joint_trajectory/goal','/alicia_controller/follow_joint_trajectory/result']
    states=[];counts=Counter();status=Counter();epochs=[];messages={k:[] for k in topics[:3]};goals=[];results=[]
    with rosbag.Bag(str(bagpath),'r') as bag:
        for topic,m,t in bag.read_messages(topics=topics):
            counts[topic]+=1
            if topic in messages:
                messages[topic].append(dict(record_ns=t.to_nsec(),stamp_ns=m.header.stamp.to_nsec(),name=list(m.name),position=list(m.position)))
            elif topic=='/alicia_d/control_reference_epoch':epochs.append(dict(record_ns=t.to_nsec(),stamp_ns=m.stamp.to_nsec(),seq=m.seq,frame_id=m.frame_id))
            elif topic=='/alicia_d/actuation_status':status[m.data]+=1
            elif topic=='/grasp/state':states.append(dict(record_ns=t.to_nsec(),stamp_ns=m.header.stamp.to_nsec(),state=m.state,active=m.active,success=m.success,message=m.message))
            elif topic.endswith('/goal'):
                goals.append(dict(record_ns=t.to_nsec(),goal_id=m.goal_id.id,joint_names=list(m.goal.trajectory.joint_names),point_count=len(m.goal.trajectory.points),last_positions=list(m.goal.trajectory.points[-1].positions)))
            else:results.append(dict(record_ns=t.to_nsec(),goal_id=m.status.goal_id.id,status=m.status.status,error_code=m.result.error_code,error_string=m.result.error_string))
    bindings=[]
    for row in samples:
        s=row['sample'];r=dict(receipt_sha256=row['sha'],control_epoch_ns=row['binding']['control_epoch_ns'],following_epoch_ns=s['epoch_ns'],source_stamp_ns=row['binding']['source_stamp_ns'],matches={})
        for topic,stamp_key,q_key in [('/alicia_d/accepted_joint_states','accepted_stamp_ns','accepted_positions_rad'),('/alicia_d/sdk_command','sdk_stamp_ns','sdk_positions_rad')]:
            stamp=s[stamp_key];wanted=s[q_key];expected_names=s['joint_names']
            hits=[m for m in messages[topic] if m['stamp_ns']==stamp]
            exact=[]
            for m in hits:
                q=dict(zip(m['name'],m['position']))
                if all(q.get(name)==value for name,value in zip(expected_names,wanted)):exact.append(m)
            nearest=min(messages[topic],key=lambda m:abs(m['stamp_ns']-stamp))
            r['matches'][topic]=dict(source_stamp_ns=stamp,exact_stamp_count=len(hits),exact_stamp_and_joint_values_count=len(exact),
                exact_messages=exact,nearest_stamp_delta_ns=nearest['stamp_ns']-stamp)
        bindings.append(r)
    def key(m):return (m['stamp_ns'],tuple(m['name']),tuple(m['position']))
    sdk=Counter(key(m) for m in messages['/alicia_d/sdk_command']);ref=Counter(key(m) for m in messages['/alicia_d/control_reference'])
    after=bagpath.stat();assert(before.st_size,before.st_mtime_ns)==(after.st_size,after.st_mtime_ns)
    output=dict(schema=1,diagnostic_only=True,execution_authorized=False,physical_success=False,
        bag=dict(path=str(bagpath),size=before.st_size,sha256=bagsha,closed_before_read=True,unchanged_size_and_mtime=True),
        selected_topics=topics,counts=dict(counts),actuation_status_counts=dict(status),control_epochs=epochs,
        bindings=bindings,sdk_and_control_reference_multisets_identical=sdk==ref,
        sdk_without_reference_count=sum((sdk-ref).values()),reference_without_sdk_count=sum((ref-sdk).values()),
        grasp_states=states,trajectory_goals=goals,trajectory_results=results,
        limitation='Recording begins after initial actuation CONFIRMED; no fresh cold-bootstrap validation.',
        script_sha256=digest(Path(__file__)),resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.time()-start,cpu_s=time.process_time()-cpu))
    out.write_text(json.dumps(output,sort_keys=True,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(output=str(out),sha256=digest(out),bag_sha256=bagsha,status_counts=dict(status),sdk_reference_same=sdk==ref,
        binding_results=[dict(sha=r['receipt_sha256'][:12],matches={k:v['exact_stamp_and_joint_values_count'] for k,v in r['matches'].items()}) for r in bindings]),indent=2),flush=True)


if __name__=='__main__':main()
