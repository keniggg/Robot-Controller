"""Bind exact archived inputs for the explicitly authorized one-off diagnosis."""
import hashlib,importlib.util,json,sys,time,os
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
P=Path(__file__).resolve().parent
PRE=Path('/tmp/handeye_live_offline_pipeline_20261124_a01')
ROOT=Path('/home/zhuyupei/alicia_wa_full')
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PREFIX='handeye_live_fixed_board_20261124T021424164516Z'
PASSIVE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_handeye_resume_20261124t020357506458z/fixed_board_passive_20261124T025351461986Z')
def read(p):return json.loads(Path(p).read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(n,v):
    with (P/n).open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False,allow_nan=False)
def require(v,s):
    if not v:raise ValueError(s)
def module(p,n):
    spec=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def main():
    start=time.monotonic_ns();old=read(PRE/'actual_inputs_01.json');records=old['records']
    require(sha(PRE/'actual_inputs_01.json')=='6acee650ea6a08086f01e28c65bc560f05ffe6493adc12c69f53e431a84b0fe4','original24 manifest changed')
    require(len(records)==24,'original24 count changed')
    previous_roles={r['station']:r['role'] for r in records}
    oldplan=read(PRE/'FROZEN_PLAN.json');base=module(PRE/'pipeline.py','original_offline_pipeline');b=base.load_helpers();np=b.np
    original_sources=read(base.OLD/'FROZEN_PLAN.json')['source_hashes'];verified={}
    for path,digest in original_sources.items():
        if path.endswith(('charuco_tracker_pixel_center_candidate.py','audit_joint_metric_identifiability.py','alicia_expanded_metric_candidate.urdf','d405_expanded_metric_candidate_eye_on_hand.yaml')):
            require(sha(path)==digest,'formal binding changed');verified[path]=digest
    require(len(verified)==4,'incomplete frozen math/model bindings')
    for r in records:
        for path,digest in r.get('sources',{}).items():require(sha(path)==digest,'old input changed '+path)
    for step in (14,15,16):
        ds=list(M.glob(PREFIX+'_s%02d_*'%step));require(len(ds)==1,'ambiguous step');d=ds[0];t=read(d/'terminal.json')
        require(t['status']=='completed' and t['commands_published']==1 and t['archive_writer']['archive_complete'],'not completed '+d.name)
        gs=list(d.glob('*post_hold_geometry.json'));require(len(gs)==1,'ambiguous geometry');g=read(gs[0]);q=np.asarray(g['accepted_positions_rad'][:6]);stamp=g['source_stamp_ns']
        _,ih=base.image_match(b,d/'evidence.bag','/bounded_response/snapshot_rgb',stamp)
        matches=[]
        with b.rosbag.Bag(str(d/'evidence.bag')) as bag:
            for _,msg,_ in bag.read_messages(topics=['/alicia_d/accepted_joint_states']):
                if msg.header.stamp.to_nsec()==g['accepted_stamp_ns']:
                    values=dict(zip(msg.name,msg.position));matches.append([values['Joint%d'%i] for i in range(1,7)])
        require(len(matches)==1 and np.max(abs(np.asarray(matches[0])-q))<1e-12,'exact joint feedback missing')
        require(abs(g['accepted_stamp_ns']-stamp)<=150000000,'sync gap exceeds original')
        events=[json.loads(l) for l in (d/'events.jsonl').read_text().splitlines()];settled=[e for e in events if e['event']=='settled'];post=[e for e in events if e['event']=='post_hold_observation'];require(len(settled)==len(post)==1,'station evidence ambiguous')
        require(post[0]['source_stamp_ns']==stamp and stamp>=settled[0]['stationary']['stationary_window_end_ns'],'post_hold identity mismatch')
        require(np.max(np.degrees(settled[0]['stationary']['joint_peak_to_peak_rad']))<=.15,'stationary predicate failed')
        require(sha(d/'robot_description.urdf')==sha(b.URDF),'model differs')
        records.append(dict(station=d.name,source=str(d),group='board_20261124',sequence=step,role='training',stamp_ns=stamp,q_rad=q.tolist(),q_deg=np.degrees(q).tolist(),camera_parameters=g['camera_parameters'],quality=g['quality'],online_T_camera_board=g['T_camera_board'],T_base_tool=g['T_base_tool'],image_matched=True,rgb_sha256=ih,bag=str(d/'evidence.bag'),topic='/bounded_response/snapshot_rgb',accepted_stamp_ns=g['accepted_stamp_ns'],epoch_ns=settled[0]['stationary']['epoch_ns'],sources={str(x):sha(x) for x in (gs[0],d/'terminal.json',d/'events.jsonl',d/'robot_description.urdf')}))
        print('MATCHED_NEW',d.name,stamp,flush=True)
    frames=read(PASSIVE/'station_frames.json');summary=read(PASSIVE/'station_summary.json');require(summary['accepted']==90 and not summary['config_changed'],'passive station expected evidence differs');by={r['stamp_ns']:r for r in frames};available=[];joints={}
    with b.rosbag.Bag(str(PASSIVE/'station.bag')) as bag:
        for topic,msg,_ in bag.read_messages(topics=['/supervisor/camera/color/image_raw','/alicia_d/accepted_joint_states']):
            ns=msg.header.stamp.to_nsec()
            if topic.endswith('image_raw') and ns in by:available.append(ns)
            elif topic.endswith('accepted_joint_states'):
                values=dict(zip(msg.name,msg.position));joints[ns]=np.array([values['Joint%d'%i] for i in range(1,7)])
    require(available,'passive raw image missing');stamps=sorted(by);twice=stamps[(len(stamps)-1)//2]+stamps[len(stamps)//2];ns=min(available,key=lambda s:(abs(2*s-twice),s));r=by[ns];q=np.asarray(r['q_rad']);lo,hi=r['bracketing_joint_stamps'];require(lo<=ns<=hi and max(ns-lo,hi-ns)<=150000000,'passive sync failure');require(lo in joints and hi in joints,'passive bracket not archived');require(np.max(abs((joints[lo]+joints[hi])/2-q))<1e-12,'passive q feedback mismatch');require(max(r['q_window_span_deg'])<=.15,'passive not stationary')
    _,ih=base.image_match(b,PASSIVE/'station.bag','/supervisor/camera/color/image_raw',ns)
    require(sha(PASSIVE/'robot_description.urdf')==sha(b.URDF),'passive URDF differs')
    records.append(dict(station=PASSIVE.name,source=str(PASSIVE),group='board_20261124',sequence=100000,role='heldout_passive_after_failed_step',stamp_ns=ns,q_rad=q.tolist(),q_deg=np.degrees(q).tolist(),camera_parameters=read(PASSIVE/'camera.json'),quality=r['quality'],online_T_camera_board=r['T_camera_board'],image_matched=True,rgb_sha256=ih,bag=str(PASSIVE/'station.bag'),topic='/supervisor/camera/color/image_raw',bracketing_joint_stamps=[lo,hi],sources={str(x):sha(x) for x in (PASSIVE/'station_frames.json',PASSIVE/'station_summary.json',PASSIVE/'camera.json',PASSIVE/'robot_description.urdf')}))
    print('MATCHED_PASSIVE',ns,'q_deg',np.degrees(q).tolist(),flush=True)
    require(all(r['role']==previous_roles[r['station']] for r in records if r['station'] in previous_roles),'old role changed')
    failed=[]
    dirs=[*M.glob(PREFIX+'_s01_*'),*M.glob(PREFIX+'_s13_*'),*M.glob(PREFIX+'_s17_*'),M/'handeye_wide_rotation_20261124T025507559856Z_s01_j6']
    for d in dirs:
        t=read(d/'terminal.json');require(t['status']=='failed','expected failed origin changed');failed.append(dict(path=str(d),status=t['status'],commands_published=t['commands_published'],reason=t.get('reason'),terminal_sha256=sha(d/'terminal.json'),included_as_observation=False))
    coverage=base.coverage(records)
    # Covariate-only dependence flag, no role changes or new repeated-pose weights.
    for r in records:
        if r['role'].startswith('heldout'):
            near=[x['station'] for x in records if x['group']==r['group'] and x['role']=='training' and max(abs(a-z) for a,z in zip(x['q_deg'],r['q_deg']))<=.5]
            r['near_training_within_point5deg']=near
    require(len(records)==28,'expected exact28 records')
    plan=dict(oldplan)
    plan.update(created_time_ns=time.time_ns(),scope='AUTHORIZED_SINGLE_OFFLINE_DIAGNOSTIC_NO_ACCEPTANCE_OR_DEPLOYMENT',source_plan=str(PRE/'FROZEN_PLAN.json'),source_plan_sha256=sha(PRE/'FROZEN_PLAN.json'),old24_manifest_sha256=sha(PRE/'actual_inputs_01.json'),script_sha256=sha(P/'pipeline_diagnostic.py'),helper_sha256=sha(P/'frozen_math_helpers.py'),prepare_script_sha256=sha(__file__),formal_source_bindings=verified,
       split='All original24 roles unchanged; only s14,s15,s16 appended as training; 025351 passive whole station heldout. Old failures and failed new roll s01 never treated as successful poses. Same current board group; old11/23 group separate.',
       coverage_gate='45deg/30deg were assistant-selected coverage targets, not user qualification. Current diagnostic is explicitly allowed with incomplete coverage; record actual range and prohibit acceptance/deployment. Original source/sync/image/numeric predicates remain.',
       solver_calls_allowed=1,old24_roles=previous_roles,failure_records=failed,capture_scope='Completed archived episodes only; current online motion never contacted',pixel_convention='same canonical detector for all new RGB; old11 frozen canonical observations retained',heldout_not_for_tuning=True)
    save('FROZEN_PLAN.json',plan)
    manifest=dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),records=records,failed_episodes=failed,coverage=coverage,diagnostic_authorized=True,created_time_ns=time.time_ns(),existing_roles_unchanged=True)
    save('approved_inputs.json',manifest)
    save('diagnostic_execution_authorization.json',dict(capture_complete=True,authorize_single_offline_fit=True,manifest_sha256=sha(P/'approved_inputs.json'),source='Parent agent explicit instruction: one independent offline diagnostic fit now, original28 specified observations, no device/ROS/deployment',scope='single_X_only_diagnostic',source_message='批准现在进行一次独立离线诊断求解并封存；保持所有已有24站角色锁定，新增s14/15/16训练，025351静止站列整站留出',created_time_ns=time.time_ns()))
    save('preparation_result.json',dict(records=len(records),roles={role:sum(x['role']==role for x in records) for role in sorted({x['role'] for x in records})},coverage=coverage,failed_episodes=failed,wall_sec=(time.monotonic_ns()-start)/1e9,fit_calls=0))
    print('FROZEN_INPUTS',len(records),coverage,flush=True)
if __name__=='__main__':main()
