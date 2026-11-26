import json,os,sys,time,shutil,subprocess
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import ROOT,BROKER,DISPATCH,unit_info
from simulation_validation.gpu_wire import atom
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'resume_r1017';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1014.json').read_bytes());changed=[p for p,h in old['canonical_source_sha256'].items() if reference(p)['sha256']!=h];assert {Path(p).name for p in changed}=={'test_virtual_feedback.py'},changed
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-render-data-r1004.service','simulation-gpu-render-task-r1005.service','simulation-resident-display-r993.service']};assert all(v.get('ActiveState') not in ('active','activating','deactivating') for v in units.values())
pause=C/'checkpoint/PAUSED.json';raw=pause.read_bytes();assert json.loads(raw)['user_paused'];(o/'previous_pause.json').write_bytes(raw)
write_new(o/'authorization.json',dict(at_utc_ns=time.time_ns(),user_request='恢复继续,可以使用子代理了',explicit_resume=True,subagents_authorized=True,new_user_deadline=None,previous_pause=reference(o/'previous_pause.json'),controlled_variable_method=True,hardware_authorized=False,lift_authorized=False))
write_new(o/'criteria.json',dict(authorization=reference(o/'authorization.json'),maximum_complete_task_entries=1,first_steps='repair only missing constructor field in fixture; independently challenge multi-axis re-probe qualification; freeze and validate before runtime',scope='independent physical-time phase until bilateral loaded closure; real-time acceptance separate',previous_world=reference(C/'runtime_review_r1008/results.json'),candidate_replay=reference(C/'actuation_candidate_checks_r1012/results.json'),previous_wiring_failure=reference(C/'actuation_wiring_checks_r1014/results.json'),source_changes=changed,prediction_source_files_unchanged=len(q['binding']['sources']),resources=resources(),free_bytes=shutil.disk_usage(C).free,storage_binding=b))
old_binding=ROOT/'storage_binding.json';raw_binding=old_binding.read_bytes();prior=json.loads(raw_binding);new=s.validate(ROOT);diff={k:[prior.get(k),new.get(k)] for k in set(prior)|set(new) if prior.get(k)!=new.get(k)};assert set(diff)<= {'mount_id'},diff
(o/'previous_storage_binding.json').write_bytes(raw_binding);write_new(o/'storage_check.json',dict(before=prior,after=new,differences=diff,free_bytes=shutil.disk_usage(C).free,total_bytes=shutil.disk_usage(C).total,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),credentials_changed=False))
if diff:atom(old_binding,new)
atom(pause,dict(user_paused=False,resume=reference(o/'authorization.json'),new_user_deadline=None));Path('/tmp/simulation_current_campaign_path').write_text(str(C)+'\n')
argv=json.loads((C/'resume_r993/display_start.json').read_bytes())['argv'];argv[argv.index('--unit')+1]='simulation-resident-display-r1017.service';argv[argv.index('--output')+1]=str(o/'display_service')
p=subprocess.run(argv,capture_output=True,text=True,timeout=20);write_new(o/'display_start.json',dict(argv=argv,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr));assert p.returncode==0,p.stderr
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1017 resumed; same SSD, sufficient space, previous evidence intact, no physical task yet')
