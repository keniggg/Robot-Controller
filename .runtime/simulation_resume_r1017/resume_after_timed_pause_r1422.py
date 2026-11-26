"""Explicit user resume after the completed five-hour save-and-pause."""
from datetime import datetime,timezone
import json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import ROOT,BROKER,DISPATCH,unit_info,launch
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'resume_r1422';assert not out.exists()
storage,binding=_storage(out,'ssd');out.mkdir()
old=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert old['user_paused'] is True
pause=json.loads((C/'deadline_r1418/paused_result/results.json').read_bytes())
assert pause['status']=='paused' and pause['all_registered_task_and_data_units_stopped'] is True
write_new(out/'previous_control.json',old)
source=C/'source_manifest_r1403.json';m=json.loads(source.read_bytes())
changed=[p for p,h in m['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
write_new(out/'source_check.json',dict(source_manifest=reference(source),canonical_count=len(m['canonical_source_sha256']),source_changed=changed))
assert not changed,changed
units={u:unit_info(u) for u in [BROKER,DISPATCH,'simulation-production-withheld-r1414.service','simulation-render-data-r1413.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for v in units.values())
write_new(out/'authorization.json',dict(schema=1,user_request='接着继续推进仿真',requested_utc='2026-11-14T01:43:35Z',
    recorded_utc=datetime.now(timezone.utc).isoformat(),previous_control=reference(out/'previous_control.json'),
    previous_pause=reference(C/'deadline_r1418/paused_result/results.json'),
    previous_phase_results=reference(C/'checkpoint_r1421/PROGRESS.json'),source_manifest=reference(source),
    new_user_deadline=None,timed_pause_request=None,expired_deadline_not_reused=True,
    automatic_resume=False,hardware_connected=False,lift_tested=False,storage_binding=binding,helper=reference(__file__)))
atom(C/'checkpoint/PAUSED.json',dict(user_paused=False,resume=reference(out/'authorization.json'),
    new_user_deadline=None,timed_pause_request=None,automatic_resume=False))
old_binding=json.loads((ROOT/'storage_binding.json').read_bytes())
write_new(out/'previous_cuda_storage_binding.json',old_binding)
_,current_binding=_storage(ROOT/'resume-r1422-unused','ssd')
diff={k:[old_binding.get(k),current_binding.get(k)] for k in set(old_binding)|set(current_binding) if old_binding.get(k)!=current_binding.get(k)}
assert old_binding['filesystem_uuid']==current_binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert set(diff)<={'device','mount_id'},diff
if diff:atom(ROOT/'storage_binding.json',current_binding)
write_new(out/'cuda_storage_rebind.json',dict(changes=diff,current_binding=current_binding,
    previous=reference(out/'previous_cuda_storage_binding.json'),credentials_changed=False,services_started=False))
display='simulation-resident-display-r1017.service';before=unit_info(display)
write_new(out/'display_before.json',before)
if before.get('ActiveState') not in ('active','activating','deactivating'):
    cmd=['/usr/bin/python3','-B','-m','simulation_validation.display_service','run',
        '--output',str(out/'display_service'),'--publication-root',str(C.parent),
        '--publication-pointer',str(C.parent/'simulation_automation_20261104_r1/serving/current.json'),
        '--listen','192.168.26.129','--port','8766','--viewer-upgrade-manifest',
        str(C/'resident_viewer_upgrade_r439/viewer-upgrade.json')]
    write_new(out/'display_start.json',launch(display,cmd,86400.))
    until=time.monotonic()+15.
    while time.monotonic()<until:
        if (out/'display_service/ready.json').exists():break
        time.sleep(.2)
    assert (out/'display_service/ready.json').exists(),'display service ready receipt missing'
write_new(out/'state.json',dict(resume=reference(out/'authorization.json'),user_paused=False,
    source_check=reference(out/'source_check.json'),new_user_deadline=None,timed_pause_request=None,
    display_after=unit_info(display),physics_started=False,cuda_started=False,old_units=units,
    boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),storage_binding=binding))
Path('/tmp/simulation_current_campaign_path').write_text(str(C)+'\n')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(C/'checkpoint_r1421')+'\n')
storage.validate(out,expected=binding)
print(json.dumps(dict(resumed=True,authorization=str(out/'authorization.json'),source_changed=changed,
    storage_rebind=diff,display_active=unit_info(display).get('ActiveState'),new_deadline=None),ensure_ascii=False))
