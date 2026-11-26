"""Explicit user resume; preserve the expired pause and freeze one diagnostic run."""
import hashlib,json,os,shutil,subprocess,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources
from simulation_validation.gpu_session_service import ROOT,BROKER,DISPATCH,unit_info
from simulation_validation.gpu_wire import atom
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'resume_r993';storage,binding=_storage(out,'ssd');out.mkdir()
manifest=C/'source_manifest_r988.json';sources=json.loads(manifest.read_bytes())['canonical_source_sha256']
changed=[p for p,h in sources.items() if reference(p)['sha256']!=h];assert not changed,changed
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes())
assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-render-data-r978.service','simulation-gpu-render-task-r979.service','simulation-resident-display-r721.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for v in units.values()),units
pause=C/'checkpoint/PAUSED.json';raw=pause.read_bytes();assert json.loads(raw)['user_paused'] is True
(out/'previous_pause.json').write_bytes(raw)
write_new(out/'authorization.json',dict(at_utc_ns=time.time_ns(),user_request='恢复,继续处理',explicit_resume=True,prior_pause=reference(out/'previous_pause.json'),expired_pause_receipt=reference(C/'timed_pause_r799/receipt.json'),new_user_deadline=None,old_deadline_reused=False,hardware_authorized=False,lift_authorized=False))
oldpath=ROOT/'storage_binding.json';prior=oldpath.read_bytes();old=json.loads(prior);new=storage.validate(ROOT)
diff={k:[old.get(k),new.get(k)] for k in set(old)|set(new) if old.get(k)!=new.get(k)}
assert set(diff)<= {'mount_id'},diff
(out/'previous_storage_binding.json').write_bytes(prior)
write_new(out/'rebind.json',dict(before=old,after=new,differences=diff,same_disk_uuid=True,services=units,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),credentials_changed=False))
assert oldpath.read_bytes()==prior
if diff:atom(oldpath,new)
storage.validate(ROOT,expected=new)
resource=resources();assert resource['memory']['MemAvailable']>6*1024**3
assert shutil.disk_usage(C).free>7*1024**3
checks=C/'graph_diagnostic_checks_r988/results.json'
assert json.loads(checks.read_bytes())['all_passed']
write_new(out/'criteria.json',dict(schema=1,authorization=reference(out/'authorization.json'),maximum_complete_task_entries=1,source_manifest=reference(manifest),source_files_verified=len(sources),changed_sources=changed,prediction_qualification_sources_verified=len(q['binding']['sources']),baseline=reference(C/'gpu_render_task_r976/criteria.json'),prior_world_failure=reference(C/'runtime_review_r983/results.json'),only_new_factor='previously checked post-timeout exact-child thread diagnostics and truthful partial-result sealing; no pre-failure physical or algorithm change',diagnostic_checks=reference(checks),diagnostic_capacity=reference(C/'graph_stack_capacity_r989/probe/results.json'),original_update_watchdog_real_sec=3,original_numeric_application_deadlines_unchanged=True,task_clock='physics',task_horizon_sim_sec=360,outer_real_watchdog_sec=1700,scene_noise_speed_model_parameters_unchanged=True,no_scene_search=True,automatic_retry=False,no_lift=True,world_truth_to_algorithm=False,acceptance='same original supplemental motion, fresh perception, registration, replanning and actual world bilateral loaded closure; separate phase only',real_time_acceptance=False,stop_on_first_failure=True,resources=resource,free_bytes=shutil.disk_usage(C).free,storage_binding=binding))
assert pause.read_bytes()==raw
atom(pause,dict(user_paused=False,explicit_resume=reference(out/'authorization.json'),previous_pause=reference(out/'previous_pause.json'),new_user_deadline=None))
Path('/tmp/simulation_current_campaign_path').write_text(str(C)+'\n')
argv=json.loads((C/'resume_review_r721/resume.json').read_bytes())['display_start']['argv']
argv[argv.index('--unit')+1]='simulation-resident-display-r993.service'
argv[argv.index('--output')+1]=str(out/'display_service')
p=subprocess.run(argv,capture_output=True,text=True,timeout=20)
write_new(out/'display_start.json',dict(argv=argv,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr))
assert p.returncode==0,p.stderr
(out/'helper.py').write_bytes(Path(__file__).read_bytes())
write_new(out/'results.json',dict(user_paused=False,old_deadline_reused=False,physics_started=False,source_unchanged=True,storage_binding=binding,display_start=reference(out/'display_start.json'),criteria=reference(out/'criteria.json')))
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\nR993：用户明确恢复；旧五小时时限已结束、不复用。已冻结一次带已验证超时诊断的完整任务对照，其他参数及原三秒内部看门狗不变。完整补视至实际世界闭合仍待验收。\n')
storage.validate(out,expected=binding)
print('R993 resumed; same SSD and unchanged sources; one diagnostic task frozen; display relay restored')
