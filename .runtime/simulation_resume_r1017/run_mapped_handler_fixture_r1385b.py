"""One parent-reviewed candidate handler composition test, no device transport."""
import importlib.util
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
P = W/'.runtime/simulation_resume_r1017/production_repair_candidate_r1382'

def child():
    assert os.environ.get('INTEGRATED_SANDBOX') == '1'
    sys.path.insert(0, str(W))
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    spec = importlib.util.spec_from_file_location('mapped_fixture_candidate_plugin', P/'candidate_plugin.py')
    plugin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(plugin)
    import pytest
    return pytest.main(['-q','-p','no:cacheprovider','--disable-warnings',
        '--rootdir',str(W),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),
        str(W/'.runtime/simulation_resume_r1017/mapped_handler_fixture_r1385b/test_mapped_contact_handler_geometry.py')],
        plugins=[plugin])

def host():
    import copy
    import shutil
    import time
    import xml.etree.ElementTree as ET
    sys.path.insert(0, str(W))
    from simulation_validation.evidence import reference, write_new
    from simulation_validation.isolation import _storage, run_isolated
    C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
    out = C/'mapped_handler_checks_r1385b'
    fixture = W/'.runtime/simulation_resume_r1017/mapped_handler_fixture_r1385b'
    staged = W/'.runtime/simulation_resume_r1017/staging_prod_chain_r1384/fixture_v2_root'
    assert not fixture.exists()
    shutil.copytree(staged, fixture)
    assert reference(fixture/'test_mapped_contact_handler_geometry.py')['sha256'] == 'e9dfac532c8a62d53438cf3024a1e639fb60855309f83548d6c04fe18fadc484'
    original = C/'source_manifest_r1341.json'
    manifest = copy.deepcopy(json.loads(original.read_bytes()))
    for p,h in manifest['canonical_source_sha256'].items():
        assert reference(p)['sha256'] == h, p
    additions = [*P.rglob('*.py'), fixture/'test_mapped_contact_handler_geometry.py',Path(__file__).resolve()]
    refs = {str(p): reference(p)['sha256'] for p in additions}
    manifest['canonical_source_sha256'].update(refs)
    manifest['retained_runtime_source_bindings'].update(refs)
    storage,binding = _storage(out,'ssd')
    out.mkdir()
    write_new(out/'source_manifest.json',manifest)
    write_new(out/'criteria.json',dict(schema=1,at_utc_ns=time.time_ns(),
        user_resume=reference(C/'resume_r1384/authorization.json'),expected_cases=9,
        source_manifest=reference(out/'source_manifest.json'),prior_checks=reference(C/'production_candidate_checks_r1383/results.json'),
        candidate_patch=reference(P/'production_candidate.patch'),test_sources=refs,
        actual_geometry=True,actual_mapped_episode=True,actual_JTC_provider_checks_with_constructed_messages=True,
        native_planning_boundary_injected=True,typed_submission_performed=False,
        no_motion_submitted_required=True,physical_steps=0,hardware_connected=False,
        complete_physical_chain_acceptance=False,automatic_retry=False,storage_binding=binding))
    result = run_isolated(out/'test',out/'source_manifest.json',[str(Path(__file__).resolve()),'child'],
                          cpus=[4,5,6,7],timeout_sec=120.)
    receipt_path = out/'test/candidate_import_receipt.json'
    receipt = json.loads(receipt_path.read_bytes()) if receipt_path.exists() else {}
    junit_path = out/'test/junit.xml'
    counts = {}
    if junit_path.exists():
        root = ET.parse(junit_path).getroot()
        suites = [root] if root.tag=='testsuite' else list(root.iter('testsuite'))
        counts = {k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
    passed = bool(result['passed'] and counts==dict(tests=9,failures=0,errors=0,skipped=0)
                  and receipt.get('tests_collected')==9 and receipt.get('exitstatus')==0)
    write_new(out/'results.json',dict(all_passed=passed,counts=counts,isolation=result,
        candidate_import_receipt=reference(receipt_path) if receipt_path.exists() else None,
        physical_steps=0,hardware_connected=False,complete_physical_chain_acceptance=False))
    storage.validate(out,expected=binding)
    print(json.dumps(dict(output=str(out),all_passed=passed,counts=counts),ensure_ascii=False))

if __name__=='__main__':
    if sys.argv[1:] == ['child']:
        raise SystemExit(child())
    if sys.argv[1:]:
        raise ValueError('host takes no arguments')
    host()
