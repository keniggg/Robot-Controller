"""One per-case checkpoint and read-only batch snapshot; no control mutation.

Preserves incomplete/no-worker failures explicitly. Never creates a successful
physical outcome or zero step count from a missing result. No services run here.
"""
import argparse,json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',choices=('A','B','C'),required=True);args=p.parse_args()
batch_ref=reference(C/'complete_batch_plan_r1344/criteria.json');batch=json.loads(checked_path(batch_ref).read_bytes());case=next(x for x in batch['cases'] if x['case_id']==args.case)
NUMBERS={'A':(1345,1346,1348,1349,1350,1351,1352),'B':(1353,1354,1356,1357,1358,1359,1360),'C':(1361,1362,1364,1365,1366,1367,1368)}
root_n,link_n,task_n,review_n,plan_n,perf_n,checkpoint_n=NUMBERS[args.case]
root=C/('gpu_render_task_r'+str(root_n));P=C/('link_r'+str(link_n))/'experiments'/('gpu_render_task_r'+str(task_n))/'physics';out=C/('checkpoint_r'+str(checkpoint_n))
assert case['launch_root']==str(root) and case['link_root']==str(P.parents[2]) and case['task_name']==P.parent.name
assert case['task_unit']=='simulation-gpu-render-task-r'+str(task_n)+'.service'
assert case['review_output']==str(C/('runtime_review_r'+str(review_n)))
assert case['runtime_plan']==str(C/('runtime_plan_r'+str(plan_n))/'criteria.json')
source_ref=reference(C/'source_manifest_r1341.json');assert batch['source_manifest']==source_ref
refs=dict(batch_plan=batch_ref,source_manifest=source_ref,user_resume=batch['user_resume'],accepted_phase_review=reference(C/'runtime_review_r1296/results.json'),retained_endpoint_source_manifest=reference(C/'source_manifest_r1281.json'),completion_source_poll_plan=reference(C/'completion_source_poll_plan_r1340/criteria.json'),completion_source_poll_checks=reference(C/'completion_source_poll_checks_r1342/results.json'))
errors=[];raw_inputs={}
def load(name,path):
 path=Path(path)
 if not path.exists():return None
 try:
  ref=reference(path);refs[name]=ref;raw=checked_path(ref).read_bytes();raw_inputs[name]=raw;return json.loads(raw)
 except (OSError,ValueError,TypeError) as exc:
  errors.append(name+': '+type(exc).__name__+': '+str(exc));return None

review=load('review',Path(case['review_output'])/'results.json')
worker=load('worker',P/'worker_results.json');marker=load('stepping_finished',P/'stepping_finished.json')
round0=load('round0',P/'round_00/results.json');iso=load('isolation',P/'isolation_result.json')
latest=load('last_live_observation',P/'latest.json')
for key,name in [('runtime_plan',case['runtime_plan']),('performance',C/('performance_r'+str(perf_n))/'results.json'),
 ('launch_criteria',root/'criteria.json'),('launch_start',root/'start.json'),('startup_failure',root/'startup_failure.json'),
 ('dependency_not_ready',root/'dependency_not_ready.json'),('startup_owner_active',root/'startup_owner_active.json'),
 ('launch_plan',root/'plan.json'),('actual_workers',root/'actual_worker.json'),('ownership_registration',root/'ownership_registration.json')]:load(key,name)
control=load('current_control',C/'checkpoint/PAUSED.json')
if not isinstance(control,dict):raise ValueError('current pause control unavailable; no checkpoint written')
worker_available=isinstance(worker,dict)
if worker_available:
 for name,value in [('review',review),('stepping_finished',marker),('round0',round0),('isolation',iso)]:
  if not isinstance(value,dict):errors.append('sealed worker lacks required '+name)
 if isinstance(marker,dict) and isinstance(round0,dict):
  if (type(worker.get('total_physical_steps')) is not int or worker['total_physical_steps']<0
    or marker.get('real_steps')!=worker['total_physical_steps']
    or not isinstance(worker.get('run_id'),str) or not worker['run_id']
    or worker['run_id']!=marker.get('run_id') or worker['run_id']!=round0.get('run_id')):
   errors.append('actual sealed physical counts/run identities disagree')
 if isinstance(iso,dict) and iso.get('source_manifest_sha256')!=source_ref['sha256']:errors.append('isolation source manifest differs')
 if isinstance(review,dict):
  if review.get('task_output')!=str(P) or review.get('source_manifest')!=source_ref:errors.append('review task/source binding differs')
  for name,key in [('worker_results.json','worker'),('stepping_finished.json','stepping_finished'),('isolation_result.json','isolation')]:
   evidence=review.get('evidence',{}).get(name)
   if key not in refs or not isinstance(evidence,dict):errors.append('review sealed snapshot missing: '+name);continue
   try:
    if evidence['original_sha256']!=refs[key]['sha256'] or evidence['snapshot']['sha256']!=refs[key]['sha256']:
     errors.append('review snapshot digest differs: '+name)
    checked_path(evidence['snapshot'])
   except (OSError,ValueError,KeyError,TypeError) as exc:errors.append('invalid review snapshot '+name+': '+str(exc))
checks=review.get('checks',{}) if isinstance(review,dict) else {}
passed=bool(not errors and worker_available and isinstance(iso,dict) and iso.get('passed') is True
 and worker.get('finalization_complete') is True and isinstance(review,dict)
 and review.get('simulation_phase_success') is True and review.get('full_task_passed') is True
 and review.get('cleanup_complete') is True and len(checks)==29 and all(v is True for v in checks.values()))
if not worker_available:classification='infrastructure_failure_no_sealed_worker'
elif errors:classification='checkpoint_evidence_incomplete_or_inconsistent'
else:classification=review.get('classification','independent_phase_not_passed_or_incomplete')
physical_steps=worker.get('total_physical_steps') if worker_available else None
source_sec=round0.get('metrics',{}).get('simulated_sec') if isinstance(round0,dict) else None
record=dict(schema=1,completion_source_poll_candidate=True,required_chain_checks=29,case_id=args.case,at_utc_ns=time.time_ns(),batch_plan=batch_ref,task_output=str(P),
 user_paused=control.get('user_paused'),work_continues=control.get('user_paused') is False,
 simulation_phase_success=passed,classification=classification,
 review_classification=review.get('classification') if isinstance(review,dict) else None,
 original_production_success_claimed=False,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
 sealed_worker_available=worker_available,physical_steps=physical_steps,simulation_time_sec=source_sec,
 physics_wall_sec=worker.get('physics_wall_sec') if worker_available else None,
 original_task_result=worker.get('original_task_result') if worker_available else None,
 failed_review_checks=[k for k,v in checks.items() if v is not True],review_check_count=len(checks),
 review_reasons=review.get('reasons') if isinstance(review,dict) else None,
 cleanup_complete=review.get('cleanup_complete') if isinstance(review,dict) else None,
 evidence_validation_errors=errors,unsealed_or_missing_counts_not_fabricated=True,
 latest_observed_physical_steps=latest.get('real_mj_step_calls') if isinstance(latest,dict) else None,
 latest_observation_is_not_sealed_total=True,current_task_unit=unit_info(case['task_unit']),
 user_pause_deadline=control.get('new_user_deadline'),automatic_resume=False,refs=refs,
 source_truth_to_algorithm=False,retained_native_results_rewritten=False,retained_checks_reexecuted=False,
 helper=reference(__file__))
storage,binding=_storage(out,'ssd');out.mkdir();record['storage_binding']=binding
control_original_ref=refs.pop('current_control');(out/'control_snapshot.json').write_bytes(raw_inputs['current_control']);refs['control_snapshot']=reference(out/'control_snapshot.json')
assert refs['control_snapshot']['sha256']==control_original_ref['sha256']
record['control_observation_original_path_and_digest']=control_original_ref
write_new(out/'PROGRESS.json',record)
headline='通过' if passed else ('未通过/证据不完整' if worker_available else '未取得封口worker结果')
(out/'PROGRESS.md').write_text('R'+str(task_n)+'独立补视至受载闭合阶段：'+headline+'。\n\n物理步数：'+str(physical_steps)+'；仿真时间：'+str(source_sec)+'秒；完整物理进程耗时：'+str(record['physics_wall_sec'])+'秒。缺失计数为null，不补成0。\n\n原任务返回、完整逐项审计、来源/快照验证错误及启动失败/依赖故障引用均在PROGRESS.json。未执行抬升或硬件；实时性能另验。旧4小时定时请求未复用；本保存器不改全局暂停控制。\n',encoding='utf-8')
# One immutable aggregate observation accompanies each explicitly saved case.
# There is no background loop, cross-case launch, overwrite or inferred rate.
rows=[]
for item in batch['cases']:
 a,b,c,d,e,f,g=NUMBERS[item['case_id']];cp=C/('checkpoint_r'+str(g))/'PROGRESS.json';entry=dict(case_id=item['case_id'],checkpoint=None,simulation_phase_success=None)
 if cp.exists():
  cp_ref=reference(cp);saved=json.loads(checked_path(cp_ref).read_bytes())
  if saved.get('batch_plan')!=batch_ref:raise ValueError('foreign batch checkpoint cannot enter aggregate')
  entry.update(checkpoint=cp_ref,status=saved.get('classification'),simulation_phase_success=saved.get('simulation_phase_success'),
   sealed_worker_available=saved.get('sealed_worker_available'),physical_steps=saved.get('physical_steps'))
 else:
  state=unit_info(item['task_unit']);dependency=Path(item['launch_root'])/'dependency_not_ready.json'
  if state.get('ActiveState') in ('active','activating','deactivating'):status='owned_task_running_or_starting'
  elif dependency.exists():status='dependency_not_ready_no_task_entry'
  else:
   scene=json.loads(checked_path(item['initial_scene']).read_bytes())
   status='not_executed_geometry_preflight_rejected' if scene.get('center_and_visibility_preflight_passed') is not True else 'not_started_or_no_checkpoint_yet'
  entry.update(status=status,unit_observation=state)
 rows.append(entry)
write_new(out/'BATCH_SNAPSHOT.json',dict(schema=1,at_utc_ns=time.time_ns(),batch_plan=batch_ref,observed_after_case=args.case,
 declared_cases=3,cases=rows,phase_pass_count=sum(x['simulation_phase_success'] is True for x in rows),
 checkpoint_count=sum(x['checkpoint'] is not None for x in rows),success_rate_inferred=False,hardware_connected=False,lift_tested=False,
 no_case_launched_by_aggregate=True,global_pause_control_unchanged=True))
storage.validate(out,expected=binding);Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
print(json.dumps(dict(output=str(out),simulation_phase_success=passed,sealed_worker_available=worker_available,
 classification=classification,evidence_validation_errors=errors),ensure_ascii=False))
