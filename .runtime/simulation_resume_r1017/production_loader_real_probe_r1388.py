"""Actual record/module loading with constructed app inputs; no motion authority."""
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation import production_candidate_loader as loader

assert os.environ.get('INTEGRATED_SANDBOX') == '1'
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
binding = loader.install_from_manifest()
assert binding is not None
from alicia_flexible_grasp.robot import contact_geometry_baseline
from simulation_validation import test_contact_geometry_baseline_candidate as fixtures
from _pytest.monkeypatch import MonkeyPatch

patches = MonkeyPatch()
api = fixtures.api.__wrapped__(patches)
factory = fixtures.case.__wrapped__(api)
cases = []
try:
    gateway_import = loader.verify_gateway(api.gateway.__new__(api.gateway))
    for domain in ('physical','wire'):
        case = factory(domain=domain)
        before = json.dumps(case.sample, sort_keys=True)
        result = contact_geometry_baseline.geometry_baseline(case.node,case.context,
            case.trajectory,case.sample,domain)
        assert len(case.calls) == 1
        expected = case.sample['accepted_positions_rad' if domain=='physical' else 'sdk_positions_rad']
        assert tuple(result.positions) == tuple(expected)
        assert all(x == 0. for x in list(result.velocities)+list(result.accelerations))
        assert before == json.dumps(case.sample, sort_keys=True)
        cases.append(dict(domain=domain,provider_calls=1,unchanged_constructed_sample=True))
    case = factory(domain='wire')
    error = ValueError('declared injected provider rejection')
    case.node.failure = error
    try:
        contact_geometry_baseline.geometry_baseline(case.node,case.context,case.trajectory,case.sample,'wire')
    except ValueError as observed:
        assert observed is error and len(case.calls) == 1
    else:
        raise AssertionError('original provider rejection was lost')
    loader.assert_current(binding)
    status = loader.audit_status()
    assert status['complete'] and not status['audit_error'] and not status['overflow']
    assert status['calls_seen'] == status['recorded_calls'] == 3
    assert status['successful_calls'] == 2 and status['rejected_calls'] == 1
    write_new(out/'results.json',dict(passed=True,binding=binding,
        gateway_import=gateway_import,import_receipt=loader.import_receipt(),audit_status=status,
        cases=cases,provider_rejection_preserved=True,actual_candidate_sources=True,
        scope='actual source-bound loader and ordinary module/observer integration; provider inputs explicitly constructed',
        live_provider_authority_claimed=False,physical_steps=0,typed_submissions=0,
        hardware_connected=False,complete_task_passed=False,helper=reference(__file__)))
finally:
    patches.undo()
