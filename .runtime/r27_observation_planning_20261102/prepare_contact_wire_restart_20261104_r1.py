"""Bind reviewed contact-evidence repair to the existing manual startup entry."""
import argparse
from copy import deepcopy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102'
F = M / 'contact_evidence_wire_fix_20261104_r1'
R = M / 'contact_evidence_wire_manual_restart_20261104_r1'
O = M / 'physical_static_contract_cache_manual_restart_20261104_r1'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(reference):
    path = Path(reference['path'])
    assert ref(path) == reference
    return json.loads(path.read_bytes())


def load(relative, sources):
    path = W / relative
    assert ref(path)['sha256'] == sources[relative]
    spec = importlib.util.spec_from_file_location('_r29_' + path.stem, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--review-sha256', required=True)
    args = parser.parse_args()
    assert __debug__ and sys.flags.no_user_site
    review_ref = dict(path=str(args.review.resolve()), sha256=args.review_sha256)
    review = checked(review_ref)
    scope_ref = ref(F / 'target_source_review_r2.json')
    scope = checked(scope_ref)
    storage = select('ssd')
    binding = storage.validate(R, expected=scope['storage_binding'])
    previous_ref = dict(path=str(O / 'release.json'),
        sha256='32b201c92e620248f86609143a60cf9b68e7ca309a94b5b3c0bb74a224bdc0e3')
    previous = checked(previous_ref)
    target_ref = review['actual_targeted_regression']
    target = checked(target_ref)
    assert target['passed'] is True and target['source_unchanged'] is True
    assert target['source_sha256'] == scope['source_sha256']
    assert target['test_files'] == scope['test_selection']
    assert review['passed'] is True
    assert review['baseline_full_regression'] == previous['baseline_full_regression']
    native = load('tools/full_stack_start.py', target['source_sha256'])
    typed = load('tools/diagnostics/verify_physical_reference_startup.py', target['source_sha256'])
    native.source_check(target['source_sha256'])

    def write(path, value):
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode()
        storage.validate(path, expected=binding)
        with path.open('xb') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)

    release = dict(schema=1, kind='inherited_full_plus_targeted',
        generation='R29_CONTACT_EVIDENCE_WIRE_MANUAL_RESTART_20261104',
        created_ns=time.time_ns(), passed=True, reviewed=True, installed=True,
        installed_meaning='Verified on-disk source only; no current runtime or physical success claim.',
        source_sha256=target['source_sha256'], source_count=len(target['source_sha256']),
        baseline_full_regression=previous['baseline_full_regression'],
        actual_targeted_regression=target_ref, source_delta=review['source_delta'],
        targeted_test_files=target['test_files'], evidence_review=review_ref,
        driver_build=previous['driver_build'], full_regression_passed=False,
        current_full_regression_executed=False, runtime_loaded=False,
        physical_grasp_verified=False, automatic_execution_authorized=False,
        preparation_instruction=ref(R / 'user_restart_instruction.json'),
        storage_binding=binding, github_sync_authorized=False,
        previous_production_release=previous_ref,
        source_snapshot=ref(F / 'source_snapshot_r2/receipt.json'))
    verification = native.release_evidence(release)
    driver_ref, driver = native.driver_build_evidence(release)
    release_ref = write(R / 'release.json', release)
    parent_ref = dict(path=str(O / 'startup_artifacts.json'),
        sha256='44b88f72539dba88381f724bba9e3f542ccae2bd187d606e84112a5ec44abe90')
    assets = deepcopy(checked(parent_ref))
    assets.update(current_release=release_ref, recorded_ns=time.time_ns(),
        preparation_instruction=release['preparation_instruction'],
        storage_binding=binding, previous_preparation_assets=parent_ref,
        github_sync_authorized=False)
    # Preserve schema6's original typed/C++ source and artifact derivation.
    typed.verify_assets(assets)
    assets_ref = write(R / 'startup_artifacts.json', assets)
    result = dict(kind='local_contact_wire_release_and_typed_assets_validation',
        passed=True, recorded_ns=time.time_ns(), operator=ref(Path(__file__)),
        release=release_ref, typed_assets=assets_ref, independent_review=review_ref,
        verification=verification, driver_build=driver_ref, source_review=scope_ref,
        nodes_started=False, ros_connected=False, motion_commands_sent=False,
        physical_grasp_verified=False, github_written=False, storage_binding=binding)
    output = write(R / 'offline_preparation_result.json', result)
    print(json.dumps(dict(passed=True, result=output, release=release_ref,
        assets=assets_ref, targeted_summary=verification['targeted_summary']), ensure_ascii=False))


if __name__ == '__main__':
    main()
