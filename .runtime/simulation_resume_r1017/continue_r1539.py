"""Record the explicit continuation and current inputs; launch no work."""
import json
import os
from pathlib import Path
import sys
from datetime import datetime, timezone

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C / 'continue_r1539'
M = C / 'source_manifest_r1521.json'
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
source = json.loads(M.read_bytes())
changed = [p for p, h in source['canonical_source_sha256'].items() if reference(p)['sha256'] != h]
assert not changed, changed
units = {u: unit_info(u) for u in [BROKER, DISPATCH, 'simulation-affinity-full-r1530.service',
    'simulation-render-data-r1529.service', 'simulation-affinity-load-r1532.service']}
assert all(v.get('ActiveState') not in ('active', 'activating', 'deactivating') for v in units.values()), units
O.mkdir()
write_new(O / 'authorization.json', dict(schema=1, user_request='继续按照要求推进',
    at_utc=datetime.now(timezone.utc).isoformat(), previous=reference(C / 'checkpoint_r1538/PROGRESS.json'),
    existing_resume=control['resume'], source_manifest=reference(M), source_changed=changed,
    canonical_source_count=len(source['canonical_source_sha256']),
    storage_binding=binding, resources=resources(), available_bytes=os.statvfs(O).f_bavail * os.statvfs(O).f_frsize,
    old_owned_units=units, resident_display=unit_info('simulation-resident-display-r1017.service'),
    no_services_started=True, physical_steps=0, user_paused=False, new_user_deadline=None,
    hardware_connected=False, lift_tested=False, helper=reference(__file__)))
storage.validate(O, expected=binding)
print(json.dumps(dict(record=str(O / 'authorization.json'), source_changed=changed,
    canonical_source_count=len(source['canonical_source_sha256']), no_services_started=True)))
