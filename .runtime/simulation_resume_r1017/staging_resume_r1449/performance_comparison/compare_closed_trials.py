"""Post-run descriptive comparison only; no review, services or physics control."""
import argparse,collections,hashlib,json,math,os,stat,subprocess,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
HERE=Path(__file__).resolve().parent

def ref(path):
 p=Path(path);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def read(path):return json.loads(Path(path).read_bytes())
def ratio(a,b):return a/b if type(a) in (float,int) and type(b) in (float,int) and b>0 else None
def inactive(unit):
 r=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','-p','MainPID'],capture_output=True,text=True,timeout=5)
 if r.returncode:raise ValueError('cannot verify unit inactivity: '+unit)
 state=dict(x.split('=',1) for x in r.stdout.splitlines() if '=' in x)
 if state.get('ActiveState') not in ('inactive','failed') or state.get('MainPID')!='0':
  raise ValueError('refuse measurement of active/unverified unit: '+unit)
 return state

def allocated(roots):
 """No symlink following; count each actual inode once across a trial's roots."""
 seen=set();items=[]
 for root in roots:
  root=Path(root);a=s=files=0
  for base,dirs,names in os.walk(root,followlinks=False):
   for name in ['.']+names+ [n for n in dirs if (Path(base)/n).is_symlink()]:
    p=Path(base) if name=='.' else Path(base)/name;v=p.lstat();key=(v.st_dev,v.st_ino)
    if key in seen:continue
    seen.add(key);a+=v.st_blocks*512;s+=v.st_size;files+=int(stat.S_ISREG(v.st_mode))
  items.append(dict(path=str(root),allocated_bytes=a,apparent_bytes=s,regular_files=files))
 return dict(roots=items,allocated_bytes=sum(x['allocated_bytes'] for x in items),
  apparent_bytes=sum(x['apparent_bytes'] for x in items),method='lstat blocks*512; inode deduplicated; symlinks not followed',
  measured_only_after_inactivity_verified=True)

def action_metrics(review):
 rows=[]
 for i,row in enumerate(review.get('actions',[]),1):
  a=row.get('accepted') or {};t=row.get('terminal') or {}
  def delta(key):
   x=a.get(key);y=t.get(key)
   return (y-x)/1e9 if type(x) is int and type(y) is int and y>=x else None
  rows.append(dict(ordinal=i,goal_id=row.get('goal_id'),verified=row.get('verified'),
   planned_source_duration_sec=a.get('duration_sec'),measured_source_action_sec=delta('source_ns'),
   measured_host_action_sec=delta('wall_monotonic_ns'),terminal_physical_step=t.get('actual_mj_step_count')))
 return rows

def load_metrics(root,actions):
 result=read(root/'results.json');rows=[json.loads(x) for x in (root/'samples.jsonl').read_bytes().splitlines() if x]
 if result.get('samples')!=len(rows):raise ValueError('sealed load count differs')
 inactive_result=result.get('unit_after',{})
 if inactive_result.get('ActiveState') not in ('inactive','failed') or inactive_result.get('MainPID')!='0':
  raise ValueError('load result does not seal an inactive task')
 numbers={x['goal_id']:x['ordinal'] for x in actions};bins=collections.defaultdict(float)
 for a,b in zip(rows,rows[1:]):
  dt=(b['at_ns']-a['at_ns'])/1e9
  if dt<0:raise ValueError('load sample host clock reversed')
  event=a.get('last_action') or {};number=numbers.get(event.get('goal_id'))
  stage=('executing_action_' if event.get('event')=='action_accepted' else 'after_action_')+str(number) if number else 'no_action_recorded_yet'
  bins[stage]+=dt
 return dict(result=ref(root/'results.json'),criteria=ref(root/'criteria.json'),samples=ref(root/'samples.jsonl'),
  sample_count=len(rows),sampler_wall_sec=result.get('wall_sec'),end_reason=result.get('end_reason'),
  observed_action_interval_wall_sec=dict(bins),intervals_are_sampled_left_endpoint_attribution=True,
  initial_unobserved_and_final_tail_not_assigned=True,
  resource_limit_reached=result.get('resource_limit_reached'),minimum_available_bytes_observed=result.get('minimum_available_bytes_observed'),
  maximum_global_growth_observed_bytes=result.get('maximum_global_growth_observed_bytes'),
  resource_stop_is_not_hard_byte_ceiling=result.get('resource_stop_is_not_hard_byte_ceiling'))

def trial(review_path,load_root):
 review=read(review_path)
 if review.get('cleanup_complete') is not True:raise ValueError('review has not sealed data-service cleanup: '+str(review_path))
 batch=read(review['batch_plan']['path'])
 case=next(x for x in batch['cases'] if x['case_id']==review['case_id'])
 state=inactive(case['task_unit']);snapshot=review.get('task_at_cleanup',{})
 if snapshot.get('ActiveState') not in ('inactive','failed') or snapshot.get('MainPID')!='0':raise ValueError('review task cleanup snapshot is active')
 physics=Path(case['link_root'])/'experiments'/case['task_name']/'physics';worker=read(physics/'worker_results.json')
 if case.get('load_unit'):inactive(case['load_unit'])
 actions=action_metrics(review);load=load_metrics(load_root,actions)
 # Every required closing record/inactivity check above precedes traversal.
 roots=[Path(case[k]) for k in ['launch_root','link_root','render_root','review_output']]+[load_root,Path(review['batch_plan']['path']).parent]
 if batch.get('absolute_budget_plan'):roots.append(Path(batch['absolute_budget_plan']['path']).parent)
 disk=allocated(roots);stream_disk={name:allocated([physics/name]) for name in ['public_sensor_stream','derived_sensor_stream']}
 final=worker.get('rgbd_final_metrics') or {};remote=final.get('remote_render') or {};pipeline=final.get('pipeline') or {}
 streams={}
 for key in ['sensor_stream','derived_sensor_stream']:
  value=final.get(key) or {};codec=value.get('storage_codec')
  streams[key]=dict(frames=value.get('frames'),record_io_sec=value.get('record_io_sec'),rejected_frames=value.get('rejected_frames'),storage_codec=codec,
   record_io_sec_per_frame=ratio(value.get('record_io_sec'),value.get('frames')))
 wall=worker.get('physics_wall_sec');source=review.get('simulation_time_sec');steps=worker.get('total_physical_steps');frames=final.get('frames')
 checks=review.get('checks') or {};rounds=worker.get('rounds') or []
 return dict(review=ref(review_path),worker=ref(physics/'worker_results.json'),source_manifest=review.get('source_manifest'),
  phase=dict(simulation_phase_success=review.get('simulation_phase_success'),classification=review.get('classification'),
   checks_passed=sum(v is True for v in checks.values()),checks_total=len(checks),failed_checks=[k for k,v in checks.items() if v is not True],
   closure_completed=review.get('closure_completed'),original_production_result=review.get('original_task_result'),
   termination=review.get('termination'),first_failure_evidence=review.get('first_failure_evidence'),
   real_time_performance_accepted=review.get('real_time_performance_accepted'),lift_tested=review.get('lift_tested'),hardware_acceptance=review.get('hardware_acceptance')),
  execution=dict(physics_wall_sec=wall,source_sec=source,physical_steps=steps,captures=frames,overall_source_sec_per_wall_sec=ratio(source,wall),
   wall_sec_per_physical_step=ratio(wall,steps),wall_sec_per_capture=ratio(wall,frames),finalization_complete=worker.get('finalization_complete'),
   publication_barrier_wait_sec=worker.get('publication_barrier_wait_sec'),phase_step_counts=review.get('phase_counts'),
   round_physics_metrics=[r.get('metrics') for r in rounds],measured_arm_travel_rad=[r.get('measured_arm_travel_rad') for r in rounds]),
  actions=actions,recording=dict(streams=streams,raw_image_io_sec=final.get('raw_image_io_sec'),render_sec=final.get('render_sec'),encoding_sec=final.get('encoding_sec'),
   sensor_owner_wait_sec=pipeline.get('owner_wait_sec'),remote={k:remote.get(k) for k in ['roundtrip_sec','windows_render_sec','windows_encode_sec','frames','max_roundtrip_sec']},
   timings_may_overlap_and_must_not_be_summed=True),load=load,ssd_disk=disk,sensor_stream_disk=stream_disk,verified_task_inactive=state)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=HERE/'comparison.json');a=p.parse_args()
 target=a.output.resolve();target.relative_to(HERE);assert not target.exists()
 # Reading either live tree or silently falling back to a partial trial is forbidden.
 baseline=trial(C/'runtime_review_r1395/results.json',C/'performance_r1396')
 candidate=trial(C/'runtime_review_r1465/results.json',C/'performance_r1466')
 benchmark=read(C/'sensor_codec_benchmark_r1446/results.json')
 be=baseline['execution'];ce=candidate['execution']
 same_duration_signature=[x['planned_source_duration_sec'] for x in baseline['actions']]==[x['planned_source_duration_sec'] for x in candidate['actions']]
 both_complete=baseline['phase']['simulation_phase_success'] is True and candidate['phase']['simulation_phase_success'] is True
 budget=read(C/'sensor_codec_absolute_budget_plan_r1460/criteria.json')
 result=dict(schema=1,baseline=baseline,candidate=candidate,
  earlier_report_invocation_failure=ref(HERE/'parent_observed_failed_invocation.json'),
  complete_task_time_comparison_available=both_complete,
  candidate_absolute_budget=dict(policy=ref(C/'sensor_codec_absolute_budget_plan_r1460/criteria.json'),
   task_growth_budget_bytes=budget['absolute_task_growth_budget_bytes'],ssd_available_floor_bytes=budget['ssd_available_floor_bytes'],
   minimum_available_before_start_bytes=budget['minimum_available_before_start_bytes'],
   resource_limit_reached=candidate['load']['resource_limit_reached'],
   minimum_available_bytes_observed=candidate['load']['minimum_available_bytes_observed'],
   maximum_global_growth_observed_bytes=candidate['load']['maximum_global_growth_observed_bytes'],
   actual_task_tree_allocated_bytes=candidate['ssd_disk']['allocated_bytes'],resource_stop_is_not_hard_byte_ceiling=True),
  descriptive_ratios=dict(physics_wall=ratio(ce['physics_wall_sec'],be['physics_wall_sec']),source_time=ratio(ce['source_sec'],be['source_sec']),
   physical_steps=ratio(ce['physical_steps'],be['physical_steps']),captures=ratio(ce['captures'],be['captures']),
   wall_per_step=ratio(ce['wall_sec_per_physical_step'],be['wall_sec_per_physical_step']),
   wall_per_capture=ratio(ce['wall_sec_per_capture'],be['wall_sec_per_capture']),
   allocated_disk=ratio(candidate['ssd_disk']['allocated_bytes'],baseline['ssd_disk']['allocated_bytes'])) if both_complete else None,
  comparability=dict(planned_action_duration_signature_equal=same_duration_signature,
   measured_arm_travel_equal=be['measured_arm_travel_rad']==ce['measured_arm_travel_rad'],action_count_equal=len(baseline['actions'])==len(candidate['actions']),
   same_path_proven=False,whole_task_codec_causal_speedup_claimed=False,
   reason=('independent full-task planning and source-stage lengths may differ; whole-task ratios are descriptive, not fixed-input codec effects'
    if both_complete else 'candidate stopped before complete phase; no complete-task time or size improvement comparison is available')),
  frozen_input_component_benchmark=dict(reference=ref(C/'sensor_codec_benchmark_r1446/results.json'),
   integrity_passed=benchmark['integrity_passed'],speed_passed=benchmark['performance_improvement_passed'],
   median_record_wall_ratio=benchmark['total_median_wall_ratio'],median_npz_byte_ratio=benchmark['median_npz_bytes_ratio'],
   original_disk_gate_passed=benchmark['disk_budget_passed'],original_all_passed=benchmark['all_passed'],historical_failure_preserved=True),
  scope='supplementary-view through independently loaded closure; no lift, hardware, production-success or realtime acceptance inferred',
  generated_utc_ns=time.time_ns(),helper=ref(__file__),services_controlled=False,physics_advanced=False)
 with target.open('x') as stream:json.dump(result,stream,ensure_ascii=False,indent=2);stream.write('\n')
 print(json.dumps(dict(output=str(target),phase_success=candidate['phase']['simulation_phase_success'],
  termination=candidate['phase']['termination'],physics_wall_sec=ce['physics_wall_sec'],source_sec=ce['source_sec'],
  physical_steps=ce['physical_steps'],captures=ce['captures'],allocated_gib=candidate['ssd_disk']['allocated_bytes']/2**30,
  minimum_available_gib=candidate['load']['minimum_available_bytes_observed']/2**30,
  resource_limit_reached=candidate['load']['resource_limit_reached'],complete_task_time_comparison_available=both_complete,
  whole_task_causal_claim=False),ensure_ascii=False))
if __name__=='__main__':main()
