#!/usr/bin/env python3
"""Sealed GEN11 task callbacks: no ROS IO, no motor or temperature topics."""
import argparse, base64, gzip, hashlib, json, threading
from collections import deque
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import rosbag, roslib.message, rospy, tf2_py, yaml
from _pytest.monkeypatch import MonkeyPatch
from test_task_modes import configured, module, base
from alicia_grasp_modes import station_compute_wait_task as wait
from alicia_flexible_grasp.robot.observation_view_gateway import _camera_configuration_contract
from alicia_grasp_modes.rgb_observation_source import digest

W=Path.cwd()
EXT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
S=EXT/'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
R=EXT/'grasp_records/20261012T140905.069509Z_022d4230fcb4456d8808a52b6c1db9ca'
E=S/'gen11_analysis/contact_promotion_evidence'
def stamp(ns): return rospy.Time(ns//10**9, ns%10**9)
def validation(v): return dict(ok=v.ok, code=v.code, reason=v.reason, terminal_for_request=v.terminal_for_request)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True); args=parser.parse_args()
    assert json.loads((R/'manifest.json').read_text())['recorder_closed'] is True
    wire=[]
    with gzip.open(E/'wire.jsonl.gz','rt') as f:
        for line in f:
            r=json.loads(line); raw=base64.b64decode(r['serialized_base64'])
            assert hashlib.sha256(raw).hexdigest()==r['serialized_sha256']
            cls=roslib.message.get_message_class(r['msg_type']);assert cls._md5sum==r['md5sum']
            wire.append((int(r['bag_ns']),r['topic'],cls().deserialize(raw)))
    phase=next(m for _,t,m in wire if t=='/grasp/near_field_phase' and m.active and m.phase_id==2)
    start=phase.header.stamp.to_nsec(); end=1791814279200000000
    session=json.loads(next(m.data for _,t,m in wire if t.endswith('/observe_return_session') and json.loads(m.data)['view_index']==2))
    lease=json.loads(next(m.data for _,t,m in wire if t.endswith('/observe_return_measurement_request') and json.loads(m.data)['view_index']==2 and json.loads(m.data)['state']=='qualified'))
    plan=next(m for _,t,m in wire if t.endswith('/preview_plan_enriched') and m.plan_id==session['view_plan_id'])
    preview=next(m for _,t,m in wire if t.endswith('/preview_plan_enriched') and m.plan_id=='2b1ab71f0919c17e5d6ce5bb')
    camera=[]; feedback=[]; transform=tf2_py.BufferCore(rospy.Duration(600.))
    with rosbag.Bag(str(R/'keyframes.bag')) as b:
        for t,m,received in b.read_messages(topics=['/grasp_record/camera_runtime_metadata','/alicia_d/accepted_joint_states','/tf','/tf_static']):
            if t.endswith('camera_runtime_metadata'): camera.append((received.to_nsec(),json.loads(m.data)['parameters']))
            elif t.endswith('accepted_joint_states'): feedback.append((received.to_nsec(),t,m))
            else:
                for tf in m.transforms:
                    (transform.set_transform_static if t=='/tf_static' else transform.set_transform)(tf,'sealed_replay')
    out=dict(scope='real ModeAware callbacks and original copy validators; replay begins at recorded phase 2 after successful handoff; no ROS IO',
        limitations=['Bag receipt order approximates task subscriber order; no hardware action or task thread scheduling reproduced.','Session, qualified lease and frozen view seeded from recorded post-handoff outputs; handoff itself not rerun.'],transitions=[],checks=[])
    mp=MonkeyPatch();n,params=configured.__wrapped__(mp)
    now=[start]; mp.setattr(rospy.Time,'now',staticmethod(lambda:stamp(now[0])))
    mp.setattr(wait.time,'monotonic',lambda:(now[0]-start)/1e9+100.)
    for name in ('loginfo','logwarn','logwarn_throttle','logerr','logerr_throttle'): mp.setattr(rospy,name,lambda *a,**k:None)
    params.update(json.loads((R/'perception_execution_configuration.json').read_text())['parameters'])
    cfg=yaml.safe_load((W/'src/alicia_flexible_grasp_supervisor/config/grasp_params.yaml').read_text())
    for k,v in cfg['grasp_6d'].items():params['/grasp_6d/'+k]=v
    params[module.SELECTION_PARAM]=deepcopy(session['selection']);params['/gui/joint_direct_mode']=False
    params['/camera']=deepcopy(next(c for ns,c in reversed(camera) if ns<=start))
    params.update({'/handeye/base_frame':'base_link','/handeye/camera_frame':'camera_link','/perception/projection_frame_convention':'ros_camera_link'})
    assert n.reset_mode_cb(None).success
    n._mode_bound_selection=deepcopy(n._mode_selection)
    n.active=True;n.stage=base.GraspStages.PLAN_PREGRASP
    n._bound_execution_plan=deepcopy(plan);n._bound_execution_plan_id=plan.plan_id;n._bound_execution_plan_digest=n._execution_plan_digest(plan)
    n.latest_grasp6d_plan=deepcopy(plan);n._execution_authority_revoked=False
    n._observe_return_session=session;n._observation_measurement_request=lease
    n._published_near_field_phase=phase;n._near_field_active=True;n._near_field_phase_id=2;n._near_field_phase_deadline_sec=phase.deadline.to_sec()
    n._following_evidence_lock=threading.RLock();n._following_epoch_ns=lease['control_epoch_ns']
    n._following_accepted_history=deque((m for ns,t,m in feedback if start-12_000_000_000<ns<start),maxlen=128)
    n._following_sdk_history=deque(maxlen=128)
    n.tf_buffer=NS(lookup_transform=lambda parent,child,when,*a:transform.lookup_transform_core(parent,child,when))
    gcfg=n._strategy_config(params['/grasp'])
    out['configuration']=dict(plan_validity=n._configured_plan_validity(gcfg),camera_sha256=digest(_camera_configuration_contract(params['/camera'])),selection=n._mode_selection)
    callbacks={'/perception/object':n.obj_cb,'/perception/object_mask':n._station_compute_task_mask_cb,
        '/perception/unknown/detector_status':n._unknown_support_status_cb,'/grasp_6d/object_geometry':n.target_geometry_cb,
        '/grasp_6d/preview_plan_enriched':n.grasp6d_preview_plan_cb,'/alicia_d/accepted_joint_states':n.accepted_joint_cb,
        '/grasp_6d/gate_audit':n._observe_return_audit_cb}
    events=[(ns,t,m) for ns,t,m in wire+feedback if start<=ns<=end and t in callbacks]
    events.extend((ns,'tick',None) for ns in range(start,end,50_000_000))
    previous=None;seen=False
    for ns,t,m in sorted(events,key=lambda row:row[0]):
        now[0]=ns
        if t=='tick':n._station_compute_task_tick()
        else:callbacks[t](m)
        record=n._station_task_record
        state=(None if record is None else record['contract']['source_ns'],None if record is None else record['pending'],n._station_task_cutoff,n._execution_authority_revoked,n._station_task_retired)
        if state!=previous:
            out['transitions'].append(dict(at_ns=ns,topic=t,record_source_ns=state[0],pending=state[1],cutoff_ns=state[2],revoked=state[3],retired=state[4]));previous=state
        if t.endswith('/preview_plan_enriched') and m.plan_id==preview.plan_id:seen=True;out['admit_source']=n._admit_source(m,plan=True);out['cached_preview_id']=n.latest_grasp6d_preview_plan.plan_id
        if t=='/grasp_6d/gate_audit' and preview.plan_id in n._observe_return_reports:
            # Separate downstream contract probe, never bypass a gate for an
            # executable result. The ordinary MRO wrapper remains unchanged.
            probe=dict(at_ns=ns,report_cached=True,
                ordinary_before_freeze=n._before_near_field_contact_freeze(preview,plan,gcfg))
            try:
                report=n._observe_return_report(preview,observed_contact=True)
                probe['original_observed_contact_report']=dict(ok=True,plan_id=report['plan_id'])
            except Exception as exc:
                probe['original_observed_contact_report']=dict(ok=False,error=str(exc))
            probe['old_bound_validation']=validation(n._validate_bound_plan_locked(plan,gcfg))
            metadata=[]
            gate,response=n._invoke_plan_bound_action(plan,gcfg,'near-field contact rebind',lambda:metadata.append('metadata-only-sentinel'))
            probe['original_contact_rebind_entry']=dict(validation=validation(gate),sentinel_calls=len(metadata),response=response)
            out['audit_probe']=probe
        if seen and t=='tick' or (t.endswith('/preview_plan_enriched') and m.plan_id==preview.plan_id):
            result,candidate=n._copy_near_field_preview_candidate(plan,start,gcfg)
            direct,dcandidate=base.GraspTaskNode._copy_near_field_preview_candidate(n,plan,start,gcfg)
            out['checks'].append(dict(at_ns=ns,task=validation(result),base=validation(direct),candidate_plan_id=None if candidate is None else candidate.plan_id,cutoff_ns=n._station_task_cutoff))
    out['source_sha256']={str(Path(x.__file__).resolve().relative_to(W)):hashlib.sha256(Path(x.__file__).read_bytes()).hexdigest() for x in (module,base,wait)}
    out['wire_sha256']=hashlib.sha256((E/'wire.jsonl.gz').read_bytes()).hexdigest()
    out['original_validators_replaced']=False
    out['preview_source_ns']=preview.header.stamp.to_nsec()
    out['first_cutoff_rejecting_preview']=next(r for r in out['transitions'] if r['cutoff_ns']>=out['preview_source_ns'])
    assert out['admit_source'] is True and out['cached_preview_id']==preview.plan_id
    assert out['checks'][0]['task']['reason']=='contact source predates measured recovery'
    assert out['checks'][0]['base']['ok'] is True
    Path(args.output).write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(dict(admit=out.get('admit_source'),cached=out.get('cached_preview_id'),first_checks=out['checks'][:2],transitions=len(out['transitions'])),indent=2))

if __name__=='__main__':main()
