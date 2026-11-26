from pathlib import Path
import hashlib,json,os,time
W=Path(__file__).resolve().parents[2]
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
S=E/'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
R=E/'grasp_records/20261012T140905.069509Z_022d4230fcb4456d8808a52b6c1db9ca'
OUT=S/'verification/gen11_finished_progress_update'
DOC=W/'docs/operations/2026-10-11-frozen-grasp-acceptance.md'
sha=lambda b:hashlib.sha256(b).hexdigest()
def file_sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
 return h.hexdigest()
assert Path('/media/zhuyupei/SanStand').is_mount() and not OUT.exists()
manifest_path=R/'manifest.json';mb=manifest_path.read_bytes();m=json.loads(mb)
assert m['state']=='complete' and m['result']=='failure' and m['recorder_closed']
command=json.loads((R/'command_result.json').read_text());recorder=json.loads((R/'recorder_outcome.json').read_text())
assert command['result']=='failure' and command['runner_finished'] and command['evidence']['runner_returncode']==6
assert recorder['bag_closed'] and recorder['active_seen'] and recorder['keyframe_count']==542
checked=[]
for row in m['files']:
 p=R/row['path'];assert p.resolve().is_file() and str(p.resolve()).startswith(str(R.resolve())+'/')
 size=p.stat().st_size;h=file_sha(p);assert size==row['size_bytes'] and h==row['sha256'],row['path']
 checked.append(dict(path=row['path'],size_bytes=size,sha256=h,matched=True))
assert manifest_path.read_bytes()==mb
manual_path=S/'gen11_finished_manual/result.json';idle_path=S/'gen11_finished_idle_verified/result.json';stop_path=S/'gen11_watch/stop_receipt.json'
manual=json.loads(manual_path.read_text());idle=json.loads(idle_path.read_text());stop=json.loads(stop_path.read_text())
assert manual['manual_restored'] and manual['gui_own_publisher_acknowledged'] and manual['verified_inactive']
assert idle['passed'] and idle['sample_count']==20 and not idle['task_active'] and idle['manual_mode']
assert idle['source_count']==877 and idle['source_matches_operational_release'] and idle['deployment_processes_unchanged']
assert idle['positions'][idle['names'].index('right_finger')]==.04975
assert stop['stopped_only_owned_readonly_observers']
release_path=Path(idle['release']);release_bytes=release_path.read_bytes();release=json.loads(release_bytes)
assert release['passed'] and sha(release_bytes)=='1d387cd58ab015344f1520fd8668fe8c10507419192542aaa759d8ac3f1b9d81'
for rel,h in release['source_sha256'].items():assert file_sha(W/rel)==h,rel
control_path=S/'continuous_authorization_20261012/control.json';control_bytes=control_path.read_bytes();assert json.loads(control_bytes)['state']=='active'
protected_path=E/'maintenance/failed_record_space_guard_protected.json'
progress_path=S/'current_progress.json';latest_path=W/'.runtime/latest_full_ros_start.json'
paths=[DOC,progress_path,latest_path,protected_path,E/'文档'/DOC.name,S/DOC.name]
before={p:p.read_bytes() for p in paths}
for p in paths:
 if str(p).startswith(str(W)+'/'):assert str(p.relative_to(W)) not in release['source_sha256']
current=json.loads(before[progress_path]);assert current['current_generation']==11 and current['active_record']==str(R)
assert current['current_deployment']==idle['deployment']
protected=json.loads(before[protected_path]);old_entries=list(protected['protected_paths']);relative=str(R.relative_to(E))
assert len(old_entries)==103 and not any(x['path']==relative for x in old_entries)
protected['protected_paths'].append(dict(path=relative,reason='GEN11 current contact preview/promotion pending and station deadline investigation; preserve complete sealed raw recording plus successful supplemental handoff evidence.'))
assert protected['protected_paths'][:len(old_entries)]==old_entries and len(protected['protected_paths'])==104
watch_path=S/'gen11_watch/station_compute_11_1791814121268627843.jsonl'
watch_bytes=watch_path.read_bytes();previews=[]
for line in watch_bytes.decode().splitlines():
 d=json.loads(line)
 if d.get('kind')=='preview':previews.append(d)
contact=[d for d in previews if d.get('valid') and d.get('diagnostic')=='CONTACT_EXECUTION_PLAN']
assert len(contact)==1 and contact[0]['plan_id']=='2b1ab71f0919c17e5d6ce5bb'
log_path=S/'gen10_fix_compute_deployment/consumers.log';log_bytes=log_path.read_bytes()
selected_lines=[];active=False;acks={};completed=None;metric=None
for line in log_bytes.decode(errors='replace').splitlines():
 if 'Observe-return measurement request: ' in line:
  d=json.loads(line.split('Observe-return measurement request: ',1)[1]);active=d['view_index']==2
 if active and 'Observe-return measurement acknowledged: ' in line:
  d=json.loads(line.split('Observe-return measurement acknowledged: ',1)[1]);acks[d['state']]=d;selected_lines.append(line)
 if 'Supplemental observation completed: ' in line:
  d=json.loads(line.split('Supplemental observation completed: ',1)[1])
  if d['view_index']==2:completed=d;selected_lines.append(line)
 if 'remote 6D pipeline metrics: ' in line:
  d=json.loads(line.split('remote 6D pipeline metrics: ',1)[1])
  if d.get('request_id')==43:metric=d;selected_lines.append(line)
 if '[Grasp] FAILED ' in line:selected_lines.append(line)
assert completed is not None and completed['view_index']==2
assert set(acks)>={'executing','requalifying','qualified'}
for state in ('executing','requalifying','qualified'):
 assert {a['participant'] for a in acks[state]['acks']}=={'unknown','remote'} and all(a['accepted'] for a in acks[state]['acks'])
frames=acks['requalifying']['acks'][0]['source_stamps_ns'];assert len(frames)==3
assert all(a['source_stamps_ns']==frames for a in acks['requalifying']['acks'])
assert metric['drop_reason']=='TARGET_PROCESSING_PENDING' and metric['stage_counts']['preview']['passed']==1 and metric['stage_counts']['promoted']['rejected']==1
now=time.time_ns()
section='''

### 第11轮：第二观察位交接完成，接触预览晋升受阻后到期失败

在既有持续授权及当前现场／20条反馈核验后，第11轮以selection11、stamp1791814147004121541启动，记录 `20261012T140905.069509Z_022d4230fcb4456d8808a52b6c1db9ca`，初始观察计划 `1edcfedd6875d970a6cbfa6a`。实际完成初始和第二观察位运动；第二观察计划 `fbcd33c225975c681283e990` 取得unknown／remote双方executing、requalifying和qualified确认，到位三帧为1791814232197519063、1791814232397658348、1791814232598614931，1791814233.508662记录 `Supplemental observation completed`。GEN10的交接权限撤销本轮未再现；这说明本轮经过了所修路径，不代表其他阶段已通过或从此不存在时序失败。

第二观察位之后，1791814278.310283422的观察器收到有效 `CONTACT_EXECUTION_PLAN` 预览 `2b1ab71f0919c17e5d6ce5bb`。request43约43.032秒的metrics记录preview通过1项，但promoted通过0／拒绝1，结果为 `TARGET_PROCESSING_PENDING`。最终1791814323.578077554释放执行槽，失败 `TARGET_LOST: station_compute_wait_expired_or_future`。本轮没有接近或闭爪；当前定位方向为接触预览到晋升的pending与station期限关系，不能将通用TARGET_LOST当作已证实现场物体消失，也不能把有效预览或观察运动完成写成接触授权／抓取成功。生产者与任务侧进一步因果分析另行封存，本节不提前断定其根因。

runner以6退出、录制自然封口，manifest于2026-10-12T14:12:08.108846Z记录complete／failure、recorder_closed=true；542组关键帧及156对观察RGB-D。逐项实读核验manifest实际 **14份文件** 的大小与SHA256全部匹配，其中bag 777,088,952字节，SHA256 `cdafe52e43e127cf7030e91a7a59e688cee77cb91e9079ee40b8363de21bf3d9`。完整清单和关联文本证据为 `verification/gen11_finished_progress_update/manifest_verification.json` 及 `lifecycle_evidence.json`。

GUI自身手动回传及独立空闲核验通过，见 `gen11_finished_manual/result.json`、`gen11_finished_idle_verified/result.json`：任务及动作空闲、20条反馈、right_finger为0.04975m，877份来源与11个进程身份保持。两只读观察器按精确归属停止，见 `gen11_watch/stop_receipt.json`。本轮录制加入空间维护保护表，条目103→104，全部原有保护（含GEN9／GEN10）保留，没有删除录制。当前active_record=null、automatic_grasp_running=false，last/current记录均指向本轮sealed failure；持续授权保持active，继续定位，仍无实物抓取成功证据。
'''
assert '### 第11轮：第二观察位交接完成' not in before[DOC].decode()
doc=before[DOC]+section.encode()
patch=dict(updated_ns=now,current_record=str(R),last_record=str(R),active_record=None,last_result='failure',current_trial_result='failure',
 previous_completed_record=current['last_record'],previous_completed_result=current['last_result'],
 last_failure_reason=m['failure_reason'],last_completed_at=m['completed_at'],record_state='complete',recorder_closed=True,
 automatic_grasp_running=False,running=False,recording_started=False,next_trial_started=False,next_generation_expected=12,
 active_work='investigating_gen11_contact_preview_promotion_pending',physical_grasp_verified=False,physical_grasp_success=False,
 continuing_user_authorization_state='active',awaiting_user_authorization=False,
 gen10_handoff_live_acceptance='GEN11_view2_executing_requalifying_qualified_and_supplement_completed; prior_revocation_not_reproduced',
 gen11_finished_manual=str(manual_path),gen11_finished_idle=str(idle_path),gen11_observer_stop_receipt=str(stop_path),
 gen11_record_verification=str(OUT/'manifest_verification.json'),gen11_lifecycle_evidence=str(OUT/'lifecycle_evidence.json'),
 gen11_finished_snapshot=dict(recorded_ns=now,result='failure',record_state='complete',recorder_closed=True,keyframe_count=542,manifest_file_count=len(checked),supplemental_view_2_completed=True,physical_grasp_verified=False),
 active_progress_update_receipt=str(OUT/'receipt.json'),
 resume_note='GEN11 sealed failure after actual second-view motion, both measurement owners and three-frame qualification passed. Contact preview was published but promotion remained TARGET_PROCESSING_PENDING until station deadline failure. No approach or closure; GUI manual/idle verified. Continuous authorization remains active.')
updates={DOC:doc,paths[4]:doc,paths[5]:doc,protected_path:(json.dumps(protected,ensure_ascii=False,indent=2)+'\n').encode()}
for p in (progress_path,latest_path):
 d=json.loads(before[p]);d.update(patch);updates[p]=(json.dumps(d,ensure_ascii=False,indent=2)+'\n').encode()
for p,b in before.items():assert p.read_bytes()==b,p
assert control_path.read_bytes()==control_bytes and manifest_path.read_bytes()==mb
OUT.mkdir();(OUT/'before').mkdir();backups=[]
for i,(p,b) in enumerate(before.items()):
 q=OUT/'before'/('%02d_'%i+p.name);q.write_bytes(b);backups.append(dict(path=str(p),backup=str(q),sha256=sha(b)))
verification=dict(passed=True,record_path=str(R),manifest_sha256=sha(mb),manifest_file_count=len(checked),state=m['state'],result=m['result'],recorder_closed=True,files=checked,raw_bytes_deleted=0)
(OUT/'manifest_verification.json').write_text(json.dumps(verification,ensure_ascii=False,indent=2)+'\n')
(OUT/'relevant_consumers.log').write_text('\n'.join(selected_lines)+'\n')
lifecycle=dict(passed=True,scope='sealed_text_evidence_not_root_cause_analysis',manifest_sha256=sha(mb),contact_preview=contact[0],measurement_acks=acks,supplement_completed=completed,request43_metrics=metric,
 source_sha256={str(watch_path):sha(watch_bytes),str(log_path):sha(log_bytes)},consumers_source_is_prefix_snapshot=True,
 preserved_excerpt_sha256=file_sha(OUT/'relevant_consumers.log'),source_count=877,
 evidence_sha256={str(p):file_sha(p) for p in (manual_path,idle_path,stop_path,release_path,control_path)})
(OUT/'lifecycle_evidence.json').write_text(json.dumps(lifecycle,ensure_ascii=False,indent=2)+'\n')
for p,b in updates.items():
 q=p.with_name(p.name+'.gen11-finished-tmp');q.write_bytes(b);os.replace(q,p);assert p.read_bytes()==b
receipt=dict(passed=True,scope='sealed_manifest_verification_protection_documentation_progress_only',record_path=str(R),document_sha256=sha(doc),manifest_file_count=len(checked),
 updated_sha256={str(p):sha(b) for p,b in updates.items()},before=backups,protection_count_before=103,protection_count_after=104,all_prior_protection_preserved=True,
 manifest_verification_sha256=file_sha(OUT/'manifest_verification.json'),lifecycle_evidence_sha256=file_sha(OUT/'lifecycle_evidence.json'),
 release_source_files_written=[],continuous_authorization_state='active',historical_failures_preserved=True,physical_grasp_success_claimed=False,ros_commands_sent=False,temperature_queried=False)
(OUT/'receipt.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'passed':True,'document_sha256':sha(doc),'manifest_files':len(checked),'protected_paths':104,'receipt':str(OUT/'receipt.json')},ensure_ascii=False))
