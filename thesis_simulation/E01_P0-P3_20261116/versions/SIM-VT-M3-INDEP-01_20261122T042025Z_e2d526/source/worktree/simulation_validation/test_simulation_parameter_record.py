from copy import deepcopy
import json
import pytest

from simulation_validation.evidence import reference, write_new
from simulation_validation.simulation_parameter_record import (
    MEASURED_POLICY, historical_contract_record)


def records(tmp_path):
    original = dict(parameters={MEASURED_POLICY: False, '/speed': .1,
                               '/mujoco_digital_twin/timeout_sec': 40.},
                    parameters_uploaded=True, launch={'historical': True})
    source = write_new(tmp_path/'original.json', original)
    derived = deepcopy(original)
    derived['parameters'][MEASURED_POLICY] = True
    derived['parameters_uploaded'] = False
    derived['simulation_derivation'] = dict(source=source,
        record_type='derived_simulation_only_parameter_record',
        captured_launch_metadata='historical, not a new hardware launch',
        changes=[dict(path='parameters.'+MEASURED_POLICY, before=False, after=True)],
        production_configuration_changed=False, upload_performed=False)
    return source, derived


def test_historical_record_is_returned_unchanged(tmp_path):
    source, _ = records(tmp_path)
    assert historical_contract_record(source) == (source, [])


def test_explicit_stricter_derivation_binds_original_and_exact_derived_bytes(tmp_path):
    source, derived = records(tmp_path)
    record = write_new(tmp_path/'derived.json', derived)
    with pytest.raises(ValueError, match='explicit simulation closure phase'):
        historical_contract_record(record)
    assert historical_contract_record(record, allow_measured_policy_derivation=True) == (
        source, [record, source])


@pytest.mark.parametrize('change', [
    'speed', 'deadline', 'missing_parameter', 'extra_parameter', 'metadata',
    'numeric_true', 'false', 'claimed_upload', 'claimed_production',
    'hidden_derivation', 'wrong_change', 'source_hash', 'source_content',
    'nested_source', 'ambiguous_grasp', 'numeric_false', 'source_already_strict'])
def test_undeclared_changes_and_invalid_provenance_reject(tmp_path, change):
    source, derived = records(tmp_path)
    policy = derived['simulation_derivation']
    if change == 'speed': derived['parameters']['/speed'] = .2
    elif change == 'deadline': derived['parameters']['/mujoco_digital_twin/timeout_sec'] = 41.
    elif change == 'missing_parameter': del derived['parameters']['/speed']
    elif change == 'extra_parameter': derived['parameters']['/skip_check'] = True
    elif change == 'metadata': derived['launch']['historical'] = False
    elif change == 'numeric_true': derived['parameters'][MEASURED_POLICY] = 1
    elif change == 'false': derived['parameters'][MEASURED_POLICY] = False
    elif change == 'claimed_upload': derived['parameters_uploaded'] = True
    elif change == 'claimed_production': policy['production_configuration_changed'] = True
    elif change == 'hidden_derivation': policy['extra'] = 'ignored?'
    elif change == 'wrong_change': policy['changes'][0]['before'] = True
    elif change == 'source_hash': policy['source']['sha256'] = '0'*64
    else:
        path = tmp_path/'original.json'
        original = json.loads(path.read_bytes())
        if change == 'source_content': original['parameters']['/speed'] = .3
        elif change == 'nested_source': original['simulation_derivation'] = {}
        elif change == 'ambiguous_grasp': original['parameters']['/grasp'] = {}
        elif change == 'numeric_false': original['parameters'][MEASURED_POLICY] = 0
        elif change == 'source_already_strict': original['parameters'][MEASURED_POLICY] = True
        path.write_text(json.dumps(original))
        if change != 'source_content': policy['source'] = reference(path)
    record = write_new(tmp_path/'derived.json', derived)
    with pytest.raises(ValueError):
        historical_contract_record(record, allow_measured_policy_derivation=True)
