"""Read-only closed-trial capacity analysis; writes only beside this script."""
import datetime,hashlib,json,math,os,stat,statistics,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017';OUT=B/'staging_resume_r1449/storage_budget'
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
GIB=1024**3

def reference(path):
 p=Path(path);return dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def document(path):return json.loads(Path(path).read_bytes())
def space():
 value=os.statvfs(C);return dict(total_bytes=value.f_blocks*value.f_frsize,available_bytes=value.f_bavail*value.f_frsize,
  free_including_reserved_bytes=value.f_bfree*value.f_frsize,block_size=value.f_frsize,
  available_inodes=value.f_favail,at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
def profile(root):
 root=Path(root);seen=set();digest=hashlib.sha256();files=directories=symlinks=0
 apparent=allocated=0;categories={};npz=[];largest=[]
 def visit(path):
  nonlocal files,directories,symlinks,apparent,allocated
  s=path.lstat();relative=str(path.relative_to(root));key=(s.st_dev,s.st_ino)
  digest.update(json.dumps([relative,s.st_mode,s.st_size,s.st_blocks,s.st_dev,s.st_ino,s.st_mtime_ns,s.st_nlink],separators=(',',':')).encode()+b'\n')
  if stat.S_ISREG(s.st_mode):files+=1
  elif stat.S_ISDIR(s.st_mode):directories+=1
  elif stat.S_ISLNK(s.st_mode):symlinks+=1
  else:raise ValueError('unexpected nonregular evidence path: '+str(path))
  if key not in seen:
   seen.add(key);apparent+=s.st_size;allocated+=s.st_blocks*512
   category=path.relative_to(root).parts[0] if path!=root else '.'
   entry=categories.setdefault(category,dict(apparent_bytes=0,allocated_bytes=0))
   entry['apparent_bytes']+=s.st_size;entry['allocated_bytes']+=s.st_blocks*512
  if stat.S_ISREG(s.st_mode):
   largest.append((s.st_blocks*512,s.st_size,relative))
   if path.name=='sensor.npz':npz.append(dict(path=str(path),size=s.st_size,allocated=s.st_blocks*512))
  if stat.S_ISDIR(s.st_mode):
   for child in sorted(path.iterdir()):visit(child)
 visit(root)
 return dict(path=str(root),apparent_bytes=apparent,allocated_bytes=allocated,files=files,directories=directories,
  symlinks=symlinks,unique_inodes=len(seen),stat_inventory_sha256=digest.hexdigest(),
  stat_inventory_is_not_file_content_sha256=True,categories=categories,
  largest_files=[dict(path=str(root/n),allocated_bytes=a,apparent_bytes=s) for a,s,n in sorted(largest,reverse=True)[:12]],
  sensor_npz_files=len(npz),sensor_npz_apparent_bytes=sum(x['size'] for x in npz),
  sensor_npz_allocated_bytes=sum(x['allocated'] for x in npz),
  largest_sensor_npz=max(npz,key=lambda x:x['size']) if npz else None)

before=space();began=time.monotonic();control=document(C/'checkpoint/PAUSED.json')
pause=document(C/'pause_r1448/PROGRESS.json');binding=pause['storage_binding']
mountinfo=Path('/proc/self/mountinfo').read_text();mount=[line for line in mountinfo.splitlines() if line.split()[4]==binding['mount_point']]
assert len(mount)==1 and mount[0].split()[2]==binding['device'] and ' - ext4 ' in mount[0]
assert '%d:%d'%(os.major(C.stat().st_dev),os.minor(C.stat().st_dev))==binding['device']
assert document(C/'source_manifest_r1444.json')['sensor_stream_codec_record']==reference(C/'sensor_codec_plan_r1443/stream_codec_record.json')
cases={}
for case,plan,review,performance in [('A','production_full_chain_plan_r1406','runtime_review_r1395','performance_r1396'),('B','production_withheld_plan_r1410','runtime_review_r1415','performance_r1416')]:
 config=document(C/plan/'criteria.json')['cases'][0];assert config['case_id']==case
 physics=Path(config['link_root'])/'experiments'/config['task_name']/'physics';worker=document(physics/'worker_results.json')
 rr=document(C/review/'results.json');assert rr['simulation_phase_success'] is True and len(rr['checks'])==29 and all(rr['checks'].values())
 roots=[Path(config[k]) for k in ['launch_root','link_root','render_root','review_output']]+[C/performance,C/plan]
 profiles=[profile(p) for p in roots]
 public=profile(physics/'public_sensor_stream');derived=profile(physics/'derived_sensor_stream');physical=profile(physics)
 cases[case]=dict(source_manifest=rr['source_manifest'],review=reference(C/review/'results.json'),plan=reference(C/plan/'criteria.json'),
  worker=reference(physics/'worker_results.json'),physics=str(physics),captures=worker['rgbd_final_metrics']['frames'],
  real_physical_steps=worker['total_physical_steps'],physics_wall_sec=worker['physics_wall_sec'],
  trial_roots=profiles,allocated_bytes=sum(p['allocated_bytes'] for p in profiles),apparent_bytes=sum(p['apparent_bytes'] for p in profiles),
  public=public,derived=derived,physics_profile=physical)
benchmark=document(C/'sensor_codec_benchmark_r1446/results.json');criteria=document(C/'sensor_codec_benchmark_r1446/criteria.json');samples=[]
for pair,sample in zip(benchmark['pairs'],criteria['inputs']):
 values={}
 for side in ['baseline','candidate']:
  rref=pair[side]['result'];assert reference(rref['path'])==rref;r=document(rref['path']);assert r['integrity_passed']
  archives=[Path(r[k]['path']) for k in ['original_archive','archive']]
  assert all(reference(p)==r[k] for p,k in zip(archives,['original_archive','archive']))
  values[side]=dict(result=rref,archive_sizes=[p.stat().st_size for p in archives],
   pair_apparent_bytes=sum(p.stat().st_size for p in archives),pair_allocated_bytes=sum(p.stat().st_blocks*512 for p in archives),
   total_append_wall_sec=r['original_append_sec']+r['derived_append_sec'])
  assert values[side]['pair_apparent_bytes']==r['total_npz_bytes']==pair[side]['total_npz_bytes']
 samples.append(dict(frame_index=sample['frame_index'],same_capture=sample['expected_eligible'],**values))
max_frames=5402;wall_limit=1700.;source_limit=360.
max_pair=max(s['candidate']['pair_allocated_bytes'] for s in samples)
# This is an empirical envelope, not a mathematical bound on all image entropy.
# A real resource guard must stop growth at the fixed absolute budget.
codec_archives=max_pair*max_frames
frame_meta_allocation=4*4096*max_frames # two frame dirs plus two small sensor.json files
metadata_ledger_allowance=128*1024**2
non_sensor=[]
for case,item in cases.items():
 retained=item['allocated_bytes']-item['public']['allocated_bytes']-item['derived']['allocated_bytes']
 scale=max(max_frames/item['captures'],wall_limit/item['physics_wall_sec'],source_limit/(item['real_physical_steps']*.002))
 non_sensor.append(dict(case=case,allocated_bytes=retained,scale=max(1.,scale),scaled_bytes=math.ceil(retained*max(1.,scale))))
other=max(x['scaled_bytes'] for x in non_sensor)
empirical=codec_archives+frame_meta_allocation+metadata_ledger_allowance+other
budget=12*GIB;reserve=20*GIB;after=space()
result=dict(schema=1,kind='read_only_absolute_capacity_analysis',source_manifest=reference(C/'source_manifest_r1444.json'),
 references=dict(agents=reference(W/'simulation_validation/AGENTS.md'),pause=reference(C/'pause_r1448/PROGRESS.json'),
 benchmark=reference(C/'sensor_codec_benchmark_r1446/results.json'),benchmark_criteria=reference(C/'sensor_codec_benchmark_r1446/criteria.json')),
 storage_binding=binding,mountinfo_line=mount[0],available_before=before,available_after=after,control_snapshot=control,
 cases=cases,frozen_codec_samples=samples,old_1446_outcome=dict(all_passed=benchmark['all_passed'],integrity_passed=benchmark['integrity_passed'],
 speed_passed=benchmark['performance_improvement_passed'],disk_ratio_passed=benchmark['disk_budget_passed'],median_npz_bytes_ratio=benchmark['median_npz_bytes_ratio'],old_ratio_max=1.50),
 envelope=dict(max_frames=max_frames,source_horizon_sec=source_limit,outer_wall_sec=wall_limit,
 largest_measured_level1_npz_pair_allocated_bytes=max_pair,projected_max_frame_npz_allocated_bytes=codec_archives,
 projected_frame_dirs_and_metadata_bytes=frame_meta_allocation,codec_metadata_and_ledger_allowance_bytes=metadata_ledger_allowance,
 other_evidence_projection=non_sensor,max_other_evidence_bytes=other,empirical_conservative_projection_bytes=empirical,
 projection_is_not_formal_image_entropy_bound=True),
 proposal=dict(absolute_task_growth_budget_bytes=budget,ssd_available_floor_bytes=reserve,
 minimum_available_before_start_bytes=budget+reserve,
 empirical_projection_headroom_bytes=budget-empirical,
 current_available_exceeds_start_requirement=after['available_bytes']>=budget+reserve,
 available_after_budget_bytes=after['available_bytes']-budget,
 one_trial_only=True,automatic_retry=False,automatic_tuning=False,
 no_observer_or_other_algorithm_factor=True,old_relative_gate_failure_preserved=True,
 new_gate_is_separate_resource_acceptance=True,
 monitor_stop_floor_formula='max(20 GiB, launch_available_bytes - 12 GiB)',
 monitor_measurement='filesystem available bytes; conservative for concurrent unrelated writers; not exact per-task allocated bytes',
 monitor_period_sec=2,original_owner_stop_contract='display_stop.json',
 preserve_all_original_physical_predicates=True,codec_evidence_check_preserved=True,
 finite_resource_stop_may_abort_task=True,guaranteed_task_completion_or_capacity_success_claimed=False),
 analysis_wall_sec=time.monotonic()-began,ssd_written=False,services_controlled=False,physics_started=False,
 physical_steps=0,hardware_connected=False,production_modified=False,old_criteria_modified=False,helper=reference(__file__))
(OUT/'analysis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(cases={k:dict(allocated_gib=v['allocated_bytes']/GIB,apparent_gib=v['apparent_bytes']/GIB,captures=v['captures']) for k,v in cases.items()},
 empirical_projection_gib=empirical/GIB,budget_gib=budget/GIB,reserve_gib=reserve/GIB,available_gib=after['available_bytes']/GIB,
 start_requirement_gib=(budget+reserve)/GIB,admissible=result['proposal']['current_available_exceeds_start_requirement'],output=str(OUT/'analysis.json')),ensure_ascii=False))
