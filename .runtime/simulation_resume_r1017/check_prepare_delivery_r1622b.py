"""Verify the isolated PREPARE guard with original endpoint and wiring tests."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.batch import resources
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from run_support_component_r1588 import CPUS, audit

C = Path('/tmp/simulation_current_campaign_path').read_text().strip()
C = Path(C)
D = Path(__file__).parent/'staging_resume_r1618'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preparation', type=Path, required=True)
    parser.add_argument('--expected-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest_path = C/'source_manifest_r1621.json'
    source_ref = reference(manifest_path)
    assert source_ref['sha256'] == '69c45caeadb28d2c6f42e08c098932fd8bb7774c88549d0ac6f1de1eb3eeca12'
    frozen = json.loads(manifest_path.read_bytes())
    out = args.output.resolve()
    assert out.parent == C and out.name.startswith('prepare_delivery_checks_r1622')
    prep_ref = reference(args.preparation)
    assert prep_ref['sha256'] == args.expected_sha256
    prep = json.loads(checked_path(prep_ref).read_bytes())
    candidate = reference(W/'simulation_validation/prepare_delivery_candidate.py')
    assert prep['candidate_at_preparation'] == candidate
    assert candidate['sha256'] == frozen['canonical_source_sha256'][candidate['path']]
    guard = checked_path(prep['test'])
    native_test = checked_path(prep['reused_native_fixture'])
    native_headers = prep['native_source_refs'] + prep['generated_header_refs']
    for ref in native_headers:
        checked_path(ref)
    runner = D/'run_prepare_delivery_checks_compat.py'
    extras = [reference(p) for p in (guard, native_test, runner)]
    manifest = dict(frozen)
    manifest['canonical_source_sha256'] = dict(frozen['canonical_source_sha256'])
    for ref in extras:
        assert ref['path'] not in manifest['canonical_source_sha256']
        manifest['canonical_source_sha256'][ref['path']] = ref['sha256']
    wiring_tests = [W/'simulation_validation'/name for name in ('test_quiesce_idle_drain_wiring.py',
                                                               'test_arm_write_barrier_wiring.py')]
    cpu = resources()
    assert set(CPUS) <= set(cpu['affinity']) and cpu['cpu_quota_us'] in (None, '-1')
    assert cpu['memory']['MemAvailable'] >= 4*1024**3
    storage, binding = _storage(out,'ssd')
    assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    assert shutil.disk_usage(C).free >= 6*1024**3
    assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused'] is False
    out.mkdir()
    test_manifest = out/'test_manifest.json'
    test_ref = write_new(test_manifest,manifest)
    criteria_path = out/'criteria.json'
    criteria = write_new(criteria_path, dict(schema=1, source_manifest=source_ref,
        preparation=prep_ref, test_manifest=test_ref, test_files=[reference(p) for p in [guard] + wiring_tests],
        guard_name=guard.name, expected_guard_ids=prep['expected_case_ids'], resources=cpu,
        max_workers=1, cpus=CPUS, limits_sec=dict(collect=30,run=120), storage_binding=binding))
    result = dict(schema=1, source_manifest=source_ref, criteria=criteria, all_passed=False,
        hardware_connected=False, physical_steps=0, latest_production_applied=False)
    began = time.monotonic()
    try:
        inventories = {}
        argv = [str(runner),'--criteria',str(criteria_path)]
        for label, limit in [('collect',30),('run',120)]:
            assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused'] is False
            phase = out/label
            evidence = run_isolated(phase,test_manifest,
                argv+(['--collect-only'] if label=='collect' else []),cpus=CPUS,timeout_sec=limit)
            result[label] = dict(isolation=reference(phase/'isolation_result.json'),
                                 stdout=reference(phase/'stdout.log'),returncode=evidence['returncode'])
            check_imports = extras + [candidate] + [reference(p) for p in wiring_tests]
            result[label]['audit'] = audit(phase,evidence,test_ref,check_imports)
            inventories[label] = json.loads((phase/'inventory.json').read_bytes())
        assert inventories['collect'] == inventories['run']
        junit = out/'run/junit.xml'
        root = ET.parse(junit).getroot()
        cases = list(root.iter('testcase'))
        result.update(executed=len(cases),guard_cases=len(inventories['run']['guard_ids']),junit=reference(junit))
        assert len(cases) == len(inventories['run']['ids'])
        assert not any(list(root.iter(tag)) for tag in ('error','failure','skipped'))
        native = out/'run/native_build.json'
        native_data = json.loads(native.read_bytes())
        assert native_data['returncode'] == 0 and not native_data['clock_derivative']
        assert sorted(native_data['project_dependencies']) == sorted(item['path'] for item in native_headers)
        receipts = sorted((out/'run/guard_case_receipts').glob('*.json'))
        decoded = [json.loads(p.read_bytes()) for p in receipts]
        assert len(decoded) == prep['expected_case_count']
        assert all(d['native_handle_destroyed'] and d['physical_steps']==0
                   and not d['actual_driver_writes'] and d['original_deadlines']==d['final_deadlines'] for d in decoded)
        assert all(reference(r['path']) == r for r in native_headers)
        result.update(all_passed=True, native=reference(native), guard_receipts=[reference(p) for p in receipts])
    except BaseException as exc:
        result['failure'] = type(exc).__name__+': '+str(exc)
        raise
    finally:
        result['wall_sec'] = time.monotonic()-began
        storage.validate(out,expected=binding)
        write_new(out/'results.json',result)
    print(json.dumps(dict(result=reference(out/'results.json'),executed=result['executed'],
                           guard_cases=result['guard_cases'],all_passed=True)))


if __name__=='__main__':
    main()
