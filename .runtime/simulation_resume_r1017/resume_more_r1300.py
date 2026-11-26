import json,sys,time,shutil,subprocess
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import BROKER,DISPATCH,unit_info
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'resume_r1300';s,b=_storage(out,'ssd');assert b['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3';out.mkdir()
pause=C/'checkpoint/PAUSED.json';before=pause.read_bytes();old=json.loads(before);assert old['user_paused'];(out/'previous_pause.json').write_bytes(before)
prior=json.loads((C/'checkpoint_r1298/PROGRESS.json').read_bytes());assert prior['simulation_phase_success'] and prior['passed_chain_checks']==28
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-gpu-render-task-r1288.service','simulation-render-data-r1287.service','simulation-resident-display-r1017.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for u,v in units.items() if u!='simulation-resident-display-r1017.service')
assert shutil.disk_usage(C).free>23*1024**3
resources_now=resources();assert resources_now['memory']['MemAvailable']>4*1024**3
request='现在已经有完整补视完成的运动记录了吗 ，继续推进更多完整补充的模拟仿真'
auth=write_new(out/'authorization.json',dict(schema=1,at_utc_ns=time.time_ns(),user_request=request,explicit_resume=True,subagents_authorized=True,new_user_deadline=None,previous_pause=reference(out/'previous_pause.json'),previous_timed_pause_completed=reference(C/'deadline_r1236/paused_result/results.json'),old_timed_request_not_reused=True,maximum_complete_task_entries=3,production_source_read_only=True,hardware_authorized=False,lift_authorized=False))
write_new(out/'criteria.json',dict(schema=1,authorization=auth,prior_checkpoint=reference(C/'checkpoint_r1298/PROGRESS.json'),source_manifest=reference(C/'source_manifest_r1281.json'),scope='three predeclared complete supplemental-view-to-loaded-closure task entries; original repeat, y+10mm, yaw+10deg; each declared algorithm outcome retained',units=units,resources=resources_now,free_bytes=shutil.disk_usage(C).free,previous_storage_binding=prior['storage_binding'],new_storage_binding=b,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),automatic_retry=False,hardware_connected=False,lift_tested=False))
timer_cmd=['systemctl','--user','disable','--now','simulation-user-pause-r1236.timer'];p=subprocess.run(timer_cmd,capture_output=True,text=True);write_new(out/'old_timer_retirement.json',dict(argv=timer_cmd,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr,original_request_and_receipts_unchanged=True));assert p.returncode==0,p.stderr
atom(pause,dict(user_paused=False,resume=auth,new_user_deadline=None,timed_pause_request=None,automatic_resume=False))
Path('/tmp/simulation_current_campaign_path').write_text(str(C)+'\n');Path('/tmp/simulation_current_checkpoint_path').write_text(str(C/'checkpoint_r1298')+'\n')
if units['simulation-resident-display-r1017.service'].get('ActiveState') not in ('active','activating'):
 argv=json.loads((C/'resume_r1228/display_start.json').read_bytes())['argv'];argv[argv.index('--output')+1]=str(out/'display_service');p=subprocess.run(argv,capture_output=True,text=True);write_new(out/'display_start.json',dict(argv=argv,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr));assert p.returncode==0,p.stderr
 time.sleep(1)
write_new(out/'ready.json',dict(resumed=True,new_user_deadline=None,display=unit_info('simulation-resident-display-r1017.service'),storage_binding=b,old_timer=unit_info('simulation-user-pause-r1236.timer')))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(out,expected=b);print('resumed; previous4h deadline retired; no new deadline; resident display restored')
