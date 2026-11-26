"""Record the user's explicit continuation; start no experiment or service."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out = C / 'resume_r1499'
assert not out.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False
previous = C / 'checkpoint_r1498/PROGRESS.json'
prior = json.loads(previous.read_bytes())
assert prior['owned_latest_trial_cleanup_complete'] is True
source = C / 'source_manifest_r1471.json'
manifest = json.loads(source.read_bytes())
changed = [p for p, h in manifest['canonical_source_sha256'].items() if reference(p)['sha256'] != h]
assert not changed, changed
names = [BROKER, DISPATCH, 'simulation-arrival-capture-full-r1484.service',
         'simulation-render-data-r1483.service', 'simulation-arrival-capture-load-r1486.service']
units = {n: unit_info(n) for n in names}
assert all(v.get('ActiveState') not in ('active', 'activating', 'deactivating') for v in units.values()), units
storage, binding = _storage(out, 'ssd')
out.mkdir()
write_new(out / 'previous_control.json', control)
write_new(out / 'authorization.json', dict(
    schema=1, user_request='继续按照要求推进', recorded_utc=datetime.now(timezone.utc).isoformat(),
    previous_control=reference(out / 'previous_control.json'), previous_progress=reference(previous),
    source_manifest=reference(source), new_user_deadline=None, timed_pause_request=None,
    automatic_resume=False, hardware_connected=False, lift_tested=False,
    scope='isolated common-source caller correction, bounded complete-task comparison, diagnostic and performance analysis',
    production_source_read_only=True, storage_binding=binding, helper=reference(__file__)))
atom(C / 'checkpoint/PAUSED.json', dict(user_paused=False, resume=reference(out / 'authorization.json'),
    new_user_deadline=None, timed_pause_request=None, automatic_resume=False))
write_new(out / 'state.json', dict(
    authorization=reference(out / 'authorization.json'), source_changed=changed, units=units,
    display=unit_info('simulation-resident-display-r1017.service'), services_started=False,
    physics_started=False, storage_binding=binding))
storage.validate(out, expected=binding)
print(json.dumps(dict(authorization=reference(out / 'authorization.json'), source_changed=changed,
    user_paused=False, new_user_deadline=None, services_started=False), ensure_ascii=False))
