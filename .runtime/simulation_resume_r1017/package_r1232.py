"""Build inert R5 review artifacts after frozen checks; no service starts."""
import difflib
import json
from pathlib import Path
import sys
import zipfile

W = Path.cwd(); sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_wire import sha
from simulation_validation.isolation import _storage
from simulation_validation.render_kit_delivery import artifacts

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
OUT = C/'windows_render_package_r1232'


def main():
    assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
    checks = C/'render_functional_checks_r1231/results.json'
    assert json.loads(checks.read_bytes())['all_passed']
    manifest = C/'source_manifest_r1231.json'
    for path, digest in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():
        assert reference(path)['sha256'] == digest, path
    plan = C/'render_functional_policy_r1230/criteria.json'
    policy = json.loads(plan.read_bytes())
    assert policy['policy'] == 'source_time_functional_30s_v1'
    assert policy['warm_frame_wall_budget_sec'] == 30.0 and policy['socket_io_timeout_sec'] == 5.0
    assert policy['windows_changed_files'] == ['render_wire.py']
    oldkit = C/'windows_render_package_r1148/kit'
    _, _, previous_descriptor = artifacts(oldkit)
    previous = previous_descriptor['files']
    names = {'windows_render_worker.py', 'render_wire.py', 'render_state.py', 'gpu_wire.py'}
    assert set(previous) == names
    source = W/'simulation_validation'
    mapping = {name:source/('render_wire_v2.py' if name == 'render_wire.py' else name)
               for name in sorted(names)}
    files = {name:reference(path)['sha256'] for name,path in mapping.items()}
    changed = sorted(name for name in files if files[name] != previous[name])
    assert changed == ['render_wire.py'], changed
    storage, binding = _storage(OUT, 'ssd'); OUT.mkdir()
    kit = OUT/'kit'; kit.mkdir(); archive = kit/'render-kit.zip'
    with zipfile.ZipFile(oldkit/'render-kit.zip') as old, zipfile.ZipFile(
            archive, 'x', compression=zipfile.ZIP_DEFLATED) as packed:
        for name,path in mapping.items():
            assert sha(old.read(name)) == previous[name]
            if name != 'render_wire.py': assert old.read(name) == path.read_bytes()
            packed.writestr(name, path.read_bytes())
        packed.writestr('reviewed_files.json', json.dumps(files, indent=2)+'\n')
        patch = ''.join(difflib.unified_diff(old.read('render_wire.py').decode().splitlines(True),
            mapping['render_wire.py'].read_text().splitlines(True),
            fromfile='r4-functional/render_wire.py', tofile='r5-functional30/render_wire.py'))
        packed.writestr('render_wire.py.patch', patch)
        packed.write(source/'WINDOWS_RENDER_FUNCTIONAL_R5.md', 'WINDOWS_RENDER_FUNCTIONAL_R5.md')
    with zipfile.ZipFile(archive) as packed:
        assert packed.testzip() is None
        assert all(sha(packed.read(name)) == digest for name,digest in files.items())
        assert json.loads(packed.read('reviewed_files.json')) == files
        assert packed.read('WINDOWS_RENDER_FUNCTIONAL_R5.md') == (source/'WINDOWS_RENDER_FUNCTIONAL_R5.md').read_bytes()
    meta = dict(schema=1, kind='explicit_local_windows_rgbd_renderer_review',
        release='windows-rtx4070-rgbd-20261112-r5-functional30', files=files,
        bundle_name=archive.name, bundle_sha256=reference(archive)['sha256'],
        bundle_bytes=archive.stat().st_size, auto_execute=False, local_windows_review_required=True,
        new_dependencies=[], mujoco_version='3.2.3', width=653, height=489, capture_hz=15,
        physics_owner='Ubuntu', physical_steps=0, complete_task_trials=0,
        windows_gpu_tested=False, windows_latency_accepted=False,
        changed_files=changed, previous_four_hashes=previous,
        previous_bundle=reference(oldkit/'render-kit.zip'),
        ubuntu_source_mapping={name:reference(path) for name,path in mapping.items()},
        ubuntu_broker_source=reference(source/'render_broker.py'),
        offline_checks=reference(checks), policy_plan=reference(plan),
        default_capture_budgets_sec=[120,2], existing_qualified_optin_capture_budgets_sec=[120,4],
        qualified_optin_capture_budgets_sec=[120,30], policy='source_time_functional_30s_v1',
        network_timeout_sec=5, session_limit_sec=1800, new_qualification_required=True,
        next_scope='one fresh120 historical-state qualification with original default120/2 after Windows local review; no physics or lift')
    write_new(kit/'render-kit.json', meta)
    descriptor, raw, validated = artifacts(kit)
    assert validated == meta and sha(raw) == meta['bundle_sha256']
    assert json.loads(descriptor) == meta
    write_new(OUT/'receipt.json', dict(storage_binding=binding,source_manifest=reference(manifest),
        kit=reference(kit/'render-kit.json'),zip=reference(archive),checks=reference(checks),
        source_files=files,windows_installation_complete=False,new_worker_qualified=False,
        previous_R4_qualification_not_relabelled=True,windows_worker_source_unchanged=True))
    (OUT/'launcher.py').write_bytes(Path(__file__).read_bytes())
    storage.validate(OUT,expected=binding)
    print(json.dumps(dict(bundle_sha256=meta['bundle_sha256'],bytes=meta['bundle_bytes'],
        worker_files=files),ensure_ascii=False))


if __name__ == '__main__':
    main()
