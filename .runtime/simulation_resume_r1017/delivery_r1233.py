"""Publish only the inert R5 review kit; no render/task session is created."""
import json
from pathlib import Path
import sys
import time

W = Path.cwd(); sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new, reference
from simulation_validation.gpu_session_service import launch, ROOT, unit_info, BROKER, DISPATCH
from simulation_validation.isolation import _storage
from simulation_validation.render_kit_delivery import artifacts

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
OUT = C/'render_kit_start_r1233'
KIT = C/'windows_render_package_r1232/kit'
UNIT = 'simulation-render-kit-r1233.service'


def main():
    assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
    _, _, meta = artifacts(KIT)
    checks = C/'render_functional_checks_r1231/results.json'
    assert json.loads(checks.read_bytes())['all_passed'] and meta['offline_checks'] == reference(checks)
    assert meta['changed_files'] == ['render_wire.py'] and meta['auto_execute'] is False
    units = {unit:unit_info(unit) for unit in [
        'simulation-gpu-render-task-r1224.service', 'simulation-render-data-r1223.service',
        BROKER, DISPATCH, UNIT]}
    assert all(value.get('ActiveState') not in ('active','activating','deactivating')
               for value in units.values()), units
    storage, binding = _storage(OUT,'ssd')
    storage.validate(ROOT, expected=json.loads((ROOT/'storage_binding.json').read_bytes()))
    access = ROOT/'access/access.json'
    access_ref = reference(access)  # Provenance only; never print credentials.
    OUT.mkdir()
    command = ['/usr/bin/python3','-B','-m','simulation_validation.render_kit_delivery','run',
        '--bundle',str(KIT),'--output',str(C/'render_kit_delivery_r1233'),
        '--access',str(access),'--lifetime-sec','1800']
    result = launch(UNIT,command,1830.)
    write_new(OUT/'start.json',result)
    ready = C/'render_kit_delivery_r1233/ready.json'; end = time.monotonic()+10
    while not ready.exists() and time.monotonic()<end:
        time.sleep(.1)
    assert ready.exists(), 'R5 inert kit delivery is not ready'
    value = json.loads(ready.read_bytes())
    assert value['bundle_sha256'] == meta['bundle_sha256'] and value['render_session_available'] is False
    assert value['physical_steps'] == 0 and value['port'] == 8770 and value['lifetime_sec'] == 1800.
    assert reference(access) == access_ref
    write_new(OUT/'receipt.json',dict(start=reference(OUT/'start.json'), ready=reference(ready),
        kit=reference(KIT/'render-kit.json'),bundle_sha256=meta['bundle_sha256'],
        source_checks=reference(checks),scope='GET-only authenticated review kit; session503; no physics/task/inference activation',
        access_file=access_ref,credentials_changed=False,units_before=units,storage_binding=binding))
    (OUT/'helper.py').write_bytes(Path(__file__).read_bytes())
    storage.validate(OUT,expected=binding)
    print(json.dumps(dict(ready=True,bundle_sha256=meta['bundle_sha256'],
        expires_epoch_sec=value['started_utc_ns']/1e9+1800,
        url='https://192.168.26.129:8770/render-kit.json'),ensure_ascii=False))


if __name__ == '__main__':
    main()
