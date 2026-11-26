"""Offline fixed-board evidence pipeline. Default never fits or accesses ROS/devices."""
import argparse,hashlib,importlib.util,json,math,os,re,sys,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
P=Path(__file__).resolve().parent
ROOT=Path('/home/zhuyupei/alicia_wa_full')
OLD=ROOT/'.runtime/handeye_refit_resume_20261124_a01'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PREFIX='handeye_live_fixed_board_20261124T021424164516Z'
INDEX=M/PREFIX
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def save(p,v):
    with Path(p).open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False,allow_nan=False)
def require(v,s):
    if not v:raise ValueError(s)
def seq(path):
    name=Path(path).name
    if name==PREFIX:return 0
    if 'wriststart_s01_j5' in name:return 1
    m=re.search(r'_s(\d+)_j\d$',name)
    require(m is not None,'unfrozen station identity '+name)
    return int(m.group(1))
def role(n,large_segment):
    return 'heldout_large_j3' if large_segment else ('heldout_numbered_station' if n>0 and n%10 in (0,8,9) else 'training')
def coverage(rows):
    values=[r['q_deg'][2] for r in rows if r['group']=='board_20261124' and r.get('image_matched')]
    baseline=next((r['q_deg'][2] for r in rows if r['group']=='board_20261124' and r['sequence']==0),None)
    return dict(matched_stations=len(values),baseline_j3_deg=baseline,max_j3_deg=max(values) if values else None,span_from_baseline_deg=max(values)-baseline if values and baseline is not None else None,
                ready=bool(values and baseline is not None and max(values)>=45. and max(values)-baseline>=30.))
def load_helpers():
    require(sha(P/'frozen_math_helpers.py')==read(P/'FROZEN_PLAN.json')['helper_sha256'],'helper hash changed')
    spec=importlib.util.spec_from_file_location('offline_frozen_helpers',P/'frozen_math_helpers.py');b=importlib.util.module_from_spec(spec);spec.loader.exec_module(b);b.cv2.setNumThreads(1);return b
def freeze():
    require(not (P/'FROZEN_PLAN.json').exists(),'already frozen')
    plan=dict(created_time_ns=time.time_ns(),scope='PREPARE_ONLY_UNTIL_PARENT_ENDS_CAPTURE_AND_AUTHORIZES_ONE_FIT',physical_commands=0,ros_connections=0,cpu_threads=1,
        old_plan_sha256=sha(OLD/'FROZEN_PLAN.json'),old_observations_sha256=sha(OLD/'canonical_observations.json'),helper_sha256=sha(P/'frozen_math_helpers.py'),script_sha256=sha(__file__),
        board_groups={'board_20261123':'11/23 unchanged board from 034715 through 073158; preserve all frozen roles from prior plan','board_20261124':'current source baseline and this exact batch prefix; board must remain fixed; moved board requires another identified group, not a fallback'},
        old_split='Keep previous 5 train / 5 heldout / 1 excluded; never promote old heldout into training',
        new_split='Baseline index0 and wriststart index1 fixed identities. Numbered s08/s09/s10 of each ten-station block are whole-station heldout. Other numbered stations initially training. From first actual J3>=35deg station onward entire chronological batch stays heldout_large_j3, even return moves. No error-dependent selection.',
        deduplicate='Within each board group, training q max-axis delta<=0.5deg from heldout or earlier kept training excluded; no repetition weighting',
        source_image='New completed station uses exact geometry.source_stamp_ns matched to /bounded_response/snapshot_rgb; source q=accepted_positions_rad plus exact accepted_stamp_ns joint feedback match. Passive baseline exact accepted station_frames stamp nearest median archived RGB. No nearest image substitution.',
        canonical='Existing hashed canonical OpenCV4.13 detector, full-frame initial ROI, scale3 source pixels (p+0.5)/3-0.5; unchanged archived SDK2.56.5 camera model; camera_link=OPT@optical; 12x9,.015,.01125,DICT_5X5_100,legacy',
        original_quality={'corners_min':35,'edge_px_min':20,'rms_px_max':1.5,'joint_window_span_deg_max':.15,'joint_stamp_separation_sec_max':.15},
        coverage_gate='This is evidence coverage, not a motion instruction: new batch measured J3 max>=45deg and >=30deg above baseline. No fit before capture-end receipt and explicit command authorization. Missing coverage leaves NOT_FITTED.',
        solver={'module':'audit_joint_metric_identifiability.py','fit':'single handeye-only six-parameter unbounded least_squares, deployedX sole start, fixed URDF and q zeros','position_unit_mm':1,'rotation_unit_deg':.1,'jac':'3-point','max_nfev':150,'xtol':1e-10,'ftol':1e-10,'gtol':1e-10,'numeric_rank':6,'max_condition':1e6,'groups':'separate fixed-board references; joint shared X only'},
        evaluation='Train-only reference per fixed-board group; original board-origin and center Euclidean errors; nine-point normal deviations; SO3 residual; entire historical grasp-failure groups external only. No fitting to external result.',
        acceptance='Original diagnostics thresholds unchanged. Data coverage or low training residual does not authorize parameter acceptance/deployment. Candidate needs independent whole-station and historical-failure assessment.',
        exclusions='No live ROS, devices, motion, formal file changes, threshold changes or dynamic fallback input paths')
    save(P/'FROZEN_PLAN.json',plan);print('FROZEN',sha(P/'FROZEN_PLAN.json'))

def image_match(b,bag,topic,stamp):
    matches=[]
    with b.rosbag.Bag(str(bag)) as archive:
        # Topic-indexed reads only; never iterate every topic of the motion bag.
        for _,msg,_ in archive.read_messages(topics=[topic]):
            if msg.header.stamp.to_nsec()==stamp:matches.append(msg)
    require(len(matches)==1,'exact RGB identity missing/duplicate '+str(stamp))
    msg=matches[0];require(msg.encoding in ('bgr8','rgb8'),'RGB encoding unsupported')
    im=b.np.frombuffer(msg.data,b.np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
    if msg.encoding=='rgb8':im=im[:,:,::-1].copy()
    return im,hashlib.sha256(bytes(msg.data)).hexdigest()

def inspect(out):
    b=load_helpers();np=b.np;plan=read(P/'FROZEN_PLAN.json');require(sha(OLD/'canonical_observations.json')==plan['old_observations_sha256'],'old observations changed')
    records=[];non_observations=[]
    for o in read(OLD/'canonical_observations.json'):
        records.append(dict(station=o['station'],group='board_20261123',role=o['role'],sequence=-1,q_deg=np.degrees(o['q_rad']).tolist(),image_matched=True,canonical_frozen=True,old_observation=o))
    source=Path(read(INDEX/'dispatch.json')['source_station']);frames=read(source/'station_frames.json');by={r['stamp_ns']:r for r in frames};available=[]
    with b.rosbag.Bag(str(source/'station.bag')) as bag:
        for _,msg,_ in bag.read_messages(topics=['/supervisor/camera/color/image_raw']):
            if msg.header.stamp.to_nsec() in by:available.append(msg.header.stamp.to_nsec())
    require(available,'no baseline raw RGB match');stamps=sorted(by);twice=stamps[(len(stamps)-1)//2]+stamps[len(stamps)//2];ns=min(available,key=lambda s:(abs(2*s-twice),s));r=by[ns]
    _,ih=image_match(b,source/'station.bag','/supervisor/camera/color/image_raw',ns)
    baseline=dict(station=source.name,source=str(source),group='board_20261124',sequence=0,role='training',stamp_ns=ns,q_rad=r['q_rad'],q_deg=np.degrees(r['q_rad']).tolist(),camera_parameters=read(source/'camera.json'),quality=r['quality'],online_T_camera_board=r['T_camera_board'],image_matched=True,rgb_sha256=ih,bag=str(source/'station.bag'),topic='/supervisor/camera/color/image_raw',sources={str(source/'station_frames.json'):sha(source/'station_frames.json'),str(source/'camera.json'):sha(source/'camera.json'),str(source/'robot_description.urdf'):sha(source/'robot_description.urdf')})
    records.append(baseline);new=[]
    for d in sorted(M.glob(PREFIX+'_*')):
        if not d.is_dir():continue
        terminal=d/'terminal.json'
        if not terminal.exists():non_observations.append(dict(path=str(d),reason='not sealed'));continue
        t=read(terminal)
        if t['status']!='completed' or t['commands_published']!=1 or not t['archive_writer']['archive_complete']:
            non_observations.append(dict(path=str(d),reason='not completed single-step observation',status=t['status'],commands=t['commands_published']));continue
        gs=list(d.glob('*post_hold_geometry.json'));require(len(gs)==1,'ambiguous post_hold geometry');g=read(gs[0]);q=np.asarray(g['accepted_positions_rad'][:6]);stamp=g['source_stamp_ns']
        _,ih=image_match(b,d/'evidence.bag','/bounded_response/snapshot_rgb',stamp)
        with b.rosbag.Bag(str(d/'evidence.bag')) as bag:
            accepted=[]
            for _,msg,_ in bag.read_messages(topics=['/alicia_d/accepted_joint_states']):
                if msg.header.stamp.to_nsec()==g['accepted_stamp_ns']:
                    values=dict(zip(msg.name,msg.position));accepted.append([values['Joint%d'%k] for k in range(1,7)])
        require(len(accepted)==1 and np.max(abs(np.asarray(accepted[0])-q))<1e-12,'accepted joint identity missing/mismatch')
        require(abs(stamp-g['accepted_stamp_ns'])<=150000000,'unsynchronized source and feedback')
        events=[json.loads(l) for l in (d/'events.jsonl').read_text().splitlines()];settled=[e for e in events if e['event']=='settled'];post=[e for e in events if e['event']=='post_hold_observation'];require(len(settled)==len(post)==1,'station-window evidence ambiguous')
        require(post[0]['source_stamp_ns']==stamp and stamp>=settled[0]['stationary']['stationary_window_end_ns'],'post_hold time mismatch')
        require(np.max(np.degrees(settled[0]['stationary']['joint_peak_to_peak_rad']))<=.15,'original stationary predicate failed')
        new.append(dict(station=d.name,source=str(d),group='board_20261124',sequence=seq(d),stamp_ns=stamp,q_rad=q.tolist(),q_deg=np.degrees(q).tolist(),camera_parameters=g['camera_parameters'],quality=g['quality'],online_T_camera_board=g['T_camera_board'],T_base_tool=g['T_base_tool'],image_matched=True,rgb_sha256=ih,bag=str(d/'evidence.bag'),topic='/bounded_response/snapshot_rgb',accepted_stamp_ns=g['accepted_stamp_ns'],epoch_ns=settled[0]['stationary']['epoch_ns'],sources={str(x):sha(x) for x in (gs[0],terminal,d/'events.jsonl',d/'robot_description.urdf')}))
    new.sort(key=lambda r:r['stamp_ns']);large=False
    for r in new:
        large=large or r['q_deg'][2]>=35.;r['role']=role(r['sequence'],large);records.append(r)
    # Do not reassign the already frozen old split.
    held=[r for r in records if r['group']=='board_20261124' and r['role'].startswith('heldout')];kept=[]
    for r in records:
        if r['group']!='board_20261124' or r['role']!='training':continue
        near=[h for h in held+kept if max(abs(a-z) for a,z in zip(r['q_deg'],h['q_deg']))<=.5]
        if near:r['role']='excluded_near_duplicate';r['duplicate_of']=near[0]['station']
        else:kept.append(r)
    report=dict(plan_sha256=sha(P/'FROZEN_PLAN.json'),records=records,non_observations=non_observations,coverage=coverage(records),fit_calls=0,status='NOT_FITTED_AWAITING_CAPTURE_END_AND_AUTHORIZATION',raw_rgb_read_policy='read indexed topic only; exact integer message stamp; payload hashed, complete large bag SHA not recalculated',created_time_ns=time.time_ns())
    save(out,report);print('MATCHED',len(records),'COVERAGE',report['coverage'],'OUTPUT',out)

def fit(manifest,completion,out):
    # This path exists for a later explicitly authorized invocation only.
    require(not out.exists(),'fresh output required');r=read(manifest);end=read(completion)
    require(r['plan_sha256']==sha(P/'FROZEN_PLAN.json'),'plan binding mismatch')
    require(end.get('capture_complete') is True and end.get('authorize_single_offline_fit') is True,'no capture-end/fit authorization')
    require(end.get('manifest_sha256')==sha(manifest),'final input manifest not bound')
    require(r.get('diagnostic_authorized') is True,'explicit diagnostic mode required'); coverage_incomplete=not r['coverage']['ready']
    b=load_helpers();np=b.np;metric=b.load_module(b.METRIC,'metric_live');X0,_=metric.handeye(b.EYE);fk=metric.MetricFk(b.URDF.read_text());e=b.pure_tracker();rows=[];obs=[]
    for rec in r['records']:
        if rec.get('canonical_frozen'):o=rec['old_observation'];C=np.asarray(o['T_camera_board']);q=np.asarray(o['q_rad'])
        else:
            for p,h in rec['sources'].items():require(sha(p)==h,'source changed '+p)
            im,ih=image_match(b,rec['bag'],rec['topic'],rec['stamp_ns']);require(ih==rec['rgb_sha256'],'RGB changed')
            model=e['RuntimeColorModel'](e['runtime_color_model_evidence'](rec['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'),sdk=b.sdk);require(model.fingerprint==rec['quality']['camera_model_fingerprint'],'camera model differs')
            detector=e['CharucoTracker'].__new__(e['CharucoTracker']);detector.detection_scale=3.;detector.detection_roi=None;detector.detection_roi_padding_px=45.;detector.dictionary=b.cv2.aruco.getPredefinedDictionary(b.cv2.aruco.DICT_5X5_100);detector.board=b.cv2.aruco.CharucoBoard((12,9),.015,.01125,detector.dictionary);detector.board.setLegacyPattern(True)
            cc,ids=detector.detect_charuco_board(im);require(ids is not None and len(ids)>=35 and detector.last_edge_clearance_px>=20,'original detector quality rejected');model.validate_rgb_detection_region(detector.last_marker_corners,cc,45.);rv,tv,rms=model.solve(detector.board.getChessboardCorners()[ids.ravel()],cc);require(rms<=1.5,'original reprojection quality rejected');C=np.eye(4);C[:3,:3]=b.cv2.Rodrigues(rv)[0];C[:3,3]=tv.ravel();C=b.OPT@C;q=np.asarray(rec['q_rad'])
            if 'T_base_tool' in rec:require(np.max(abs(fk(q)-np.asarray(rec['T_base_tool'])))<1e-8,'FK domain mismatch')
            o=dict(station=rec['station'],T_camera_board=C.tolist(),q_rad=q.tolist(),stamp_ns=rec['stamp_ns'],corner_ids=ids.ravel().tolist(),source_uv=cc.reshape(-1,2).tolist(),rms_px=rms)
        o=dict(o,group=rec['group'],role=rec['role']);obs.append(o);rows.append(dict(q=q,C=C,fk=fk,group=rec['group'],role=rec['role']))
    train=[x for x in rows if x['role']=='training'];require(all(sum(x['group']==g for x in train)>=3 for g in {x['group'] for x in train}),'insufficient distinct training stations per board')
    fun=lambda z:metric.centered_residual(train,X0,np.r_[z,np.zeros(4)],.1);J=metric.central_jacobian(fun,np.zeros(6),.001);_,s,v=np.linalg.svd(J,full_matrices=False);rank=int(np.sum(s>max(s[0]*1e-7,1e-6)));require(rank==6 and s[0]/s[-1]<1e6,'numeric identifiability failed')
    out.mkdir();save(out/'canonical_observations.json',obs);save(out/'fit_inputs.json',dict(manifest_sha256=sha(manifest),completion_sha256=sha(completion),singular_values=s.tolist(),rank=rank,condition=float(s[0]/s[-1])))
    result=b.least_squares(fun,np.zeros(6),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10);z=result.x;X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=metric.matrix(b.Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
    save(out/'candidate_frozen.json',dict(X_tool_camera_link=X.tolist(),z=z.tolist(),fit_calls=1,success=bool(result.success),status=int(result.status),message=result.message,nfev=int(result.nfev),cost=float(result.cost),optimality=float(result.optimality),translation_shift_mm=float(np.linalg.norm(z[:3])),rotation_shift_deg=float(np.linalg.norm(z[3:6])),coverage_incomplete=coverage_incomplete,acceptance_eligible=False,scope='DIAGNOSTIC_NOT_ACCEPTED_OR_DEPLOYED',input_manifest_sha256=sha(manifest),plan_sha256=sha(P/'FROZEN_PLAN.json')))
    # Evaluation is explicit, group-specific, training reference only.
    comparison={}
    for name,xx in [('deployed',X0),('archived18',np.asarray(read(b.OLD)['results']['archived18_bounded']['X_tool_camera_link'])),('new',X)]:
        values=[]
        for group in sorted({x['group'] for x in rows}):
            grouped=[(row,o) for row,o in zip(rows,obs) if row['group']==group];TT=[row['fk'](row['q'])@xx@row['C'] for row,o in grouped];Ttrain=[t for t,(row,o) in zip(TT,grouped) if row['role']=='training'];ref=np.eye(4);ref[:3,3]=np.mean([t[:3,3] for t in Ttrain],axis=0);ref[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(np.array([t[:3,:3] for t in Ttrain]))))
            for t,(row,o) in zip(TT,grouped):
                normal=((t@b.GRID.T-ref@b.GRID.T)[:3].T@ref[:3,2])*1000;values.append(dict(station=o['station'],group=group,role=row['role'],origin_mm=float(np.linalg.norm(t[:3,3]-ref[:3,3])*1000),center_mm=float(np.linalg.norm((t@b.CENTER-ref@b.CENTER)[:3])*1000),nine_signed_normal_mm=normal.tolist(),rotation_deg=float(np.linalg.norm(metric.from_matrix(ref[:3,:3].T@t[:3,:3]).as_rotvec())*180/np.pi)))
        comparison[name]=values
    save(out/'per_station_comparison.json',comparison);
    audits=[]
    for label,point in [('initial',np.zeros(6)),('solution',z)]:
        for step in (.001,.003):
            Jj=metric.central_jacobian(fun,point,step);_,ss,vv=np.linalg.svd(Jj,full_matrices=False);threshold=max(ss[0]*1e-7,1e-6);rr=int(np.sum(ss>threshold));audits.append(dict(point=label,step=step,rank=rr,singular_values=ss.tolist(),condition=float(ss[0]/ss[-1]) if rr==6 else None,weakest_direction=vv[-1].tolist(),noise_unit_sensitivity=np.sqrt(np.diag(np.linalg.pinv(Jj.T@Jj,rcond=1e-14))).tolist()))
    save(out/'identifiability.json',audits);print('FROZEN_CANDIDATE',out/'candidate_frozen.json',sha(out/'candidate_frozen.json'))

def selftest():
    cases=[('zero',role(0,False)=='training'),('numbered8',role(8,False)=='heldout_numbered_station'),('numbered20',role(20,False)=='heldout_numbered_station'),('large_overrides_index',role(11,True)=='heldout_large_j3'),('old_failure_never_input',not any('grasp_records' in x for x in (str(INDEX),str(OLD)))),('coverage_missing',not coverage([])['ready']),('small_span_blocks',not coverage([dict(group='board_20261124',sequence=0,q_deg=[0,0,3,0,0,0],image_matched=True),dict(group='board_20261124',sequence=2,q_deg=[0,0,24,0,0,0],image_matched=True)])['ready']),('large_span_allowed_only_as_data',coverage([dict(group='board_20261124',sequence=0,q_deg=[0,0,3,0,0,0],image_matched=True),dict(group='board_20261124',sequence=99,q_deg=[0,0,45,0,0,0],image_matched=True)])['ready'])]
    require(all(v for _,v in cases),'offline logic check failed');save(P/'selftest.json',dict(cases=[dict(name=k,passed=v) for k,v in cases],fit_calls=0,physical_steps=0,ros_connections=0));print('SELFTEST',len(cases),'passed; no fit')

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--freeze',action='store_true');a.add_argument('--self-test',action='store_true');a.add_argument('--inspect',type=Path);a.add_argument('--fit',type=Path);a.add_argument('--completion',type=Path);a.add_argument('--output',type=Path);args=a.parse_args()
    if args.freeze:freeze()
    elif args.self_test:selftest()
    elif args.inspect:inspect(args.inspect)
    elif args.fit:
        require(args.completion is not None and args.output is not None,'explicit completion and fresh output required');fit(args.fit,args.completion,args.output)
    else:a.print_help()
