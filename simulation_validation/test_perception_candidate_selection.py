"""Fixed caller selection and actual child lifecycle; no grasp acceptance."""
import copy
import json
import os
from pathlib import Path
import types

import pytest

from simulation_validation import perception_candidate_selection as m
from simulation_validation.evidence import reference


@pytest.fixture
def selected(monkeypatch, tmp_path):
    root = tmp_path / 'owner'
    root.mkdir()
    destination = root / 'perception'
    destination.mkdir()
    binding = dict(backend='ssd', filesystem_type='ext4', filesystem_uuid='constructed-ssd')
    alias = dict(host_path=str(root), physical_storage_binding=binding,
        same_physical_output=True, copy_or_fallback=False,
        device=root.stat().st_dev, inode=root.stat().st_ino)
    (root / 'storage_alias.json').write_text(json.dumps(alias))
    record = m.record_for_current_runtime(binding)
    rp = tmp_path / 'record.json'
    mp = tmp_path / 'manifest.json'

    def save(value=None, alias_value=None):
        rp.write_text(json.dumps(record if value is None else value))
        rr = reference(rp)
        canonical = dict(record['source_files'])
        for ref in (record['original_source'], record['candidate_source'], rr):
            canonical[ref['path']] = ref['sha256']
        mp.write_text(json.dumps(dict(canonical_source_sha256=canonical,
            perception_candidate_record=rr)))
        if alias_value is not None:
            (root / 'storage_alias.json').write_text(json.dumps(alias_value))
        return rr

    save()
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST', str(mp))
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT', str(root))
    monkeypatch.setenv('INTEGRATED_SANDBOX', '1')
    monkeypatch.setenv('INTEGRATED_HOST_NET_NS', 'constructed-host-namespace')
    return types.SimpleNamespace(root=root, output=destination, record=record,
        original=record['original_source'], candidate=record['candidate_source'],
        record_path=rp, manifest=mp, alias=alias, save=save)


def test_missing_manifest_keeps_selection_off_without_source_inspection(monkeypatch, tmp_path):
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST', raising=False)
    monkeypatch.setattr(m, 'accepted_checks', lambda: pytest.fail('unselected proof inspected'))
    assert m.selected_candidate(tmp_path / 'absent', None) is None
    assert not list(tmp_path.iterdir())


def test_unselected_manifest_keeps_original_route_without_outputs(monkeypatch, tmp_path):
    path = tmp_path / 'manifest.json'
    path.write_text('{}')
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST', str(path))
    monkeypatch.setattr(m, 'accepted_checks', lambda: pytest.fail('unselected proof inspected'))
    assert m.selected_candidate(tmp_path / 'absent', None) is None
    assert not (tmp_path / 'absent').exists()


def test_builder_binds_fixed_candidate_and_actual_retained_118_case_evidence(selected):
    record = selected.record
    assert record['candidate_source'] == dict(path=str(m.CANDIDATE), sha256=m.CANDIDATE_SHA)
    assert record['original_source'] == dict(path=str(m.ORIGINAL), sha256=m.ORIGINAL_SHA)
    assert record['targeted_checks'] == reference(m.CHECKS)
    assert record['targeted_criteria'] == reference(m.CRITERIA)
    assert record['check_execution_manifest'] == reference(m.EXECUTION_MANIFEST)
    assert record['production_applied'] is False


def test_valid_fixed_selection_does_not_import_candidate_or_create_files(selected):
    before = sorted(str(p) for p in selected.root.rglob('*'))
    result = m.selected_candidate(selected.output, selected.original)
    assert result.source == selected.candidate and result.verified is None
    assert sorted(str(p) for p in selected.root.rglob('*')) == before


@pytest.mark.parametrize('field,value', [
    ('schema', True), ('enabled', 1), ('policy', 'different'),
    ('candidate_changes_original_caller', False),
    ('original_application_deadlines_changed', True),
    ('source_message_bytes_or_stamps_changed', True),
    ('production_applied', True), ('hardware_connected', True), ('motion_authorized', True)])
def test_wrong_types_or_expanded_authority_are_rejected(selected, field, value):
    selected.save(dict(selected.record, **{field: value}))
    with pytest.raises(ValueError):
        m.selected_candidate(selected.output, selected.original)


def test_record_cannot_select_another_source_even_if_hash_is_valid(selected):
    selected.save(dict(selected.record, candidate_source=selected.original))
    with pytest.raises(ValueError, match='fixed role/proof'):
        m.selected_candidate(selected.output, selected.original)


def test_record_hash_mutation_is_rejected(selected):
    selected.record_path.write_text('{}')
    with pytest.raises(ValueError, match='source bytes changed'):
        m.selected_candidate(selected.output, selected.original)


@pytest.mark.parametrize('which', ['record', 'candidate', 'selector'])
def test_manifest_must_bind_record_candidate_and_selector(selected, which):
    value = json.loads(selected.manifest.read_text())
    path = (str(selected.record_path) if which == 'record' else selected.candidate['path']
        if which == 'candidate' else str(m.SOURCE_DIRECTORY / 'perception_candidate_selection.py'))
    value['canonical_source_sha256'].pop(path)
    selected.manifest.write_text(json.dumps(value))
    with pytest.raises(ValueError, match='not bound by manifest'):
        m.selected_candidate(selected.output, selected.original)


def test_requested_original_identity_cannot_be_relabelled(selected):
    with pytest.raises(ValueError, match='requested original source'):
        m.selected_candidate(selected.output, selected.candidate)


@pytest.mark.parametrize('which', ['sandbox', 'namespace'])
def test_selected_source_requires_real_isolation_contract(selected, monkeypatch, which):
    if which == 'sandbox':
        monkeypatch.setenv('INTEGRATED_SANDBOX', '0')
    else:
        monkeypatch.setenv('INTEGRATED_HOST_NET_NS', os.readlink('/proc/self/ns/net'))
    with pytest.raises(ValueError, match='requires'):
        m.selected_candidate(selected.output, selected.original)


@pytest.mark.parametrize('field,value', [('same_physical_output', False), ('copy_or_fallback', True), ('inode', -1)])
def test_wrong_physical_storage_alias_is_rejected(selected, field, value):
    selected.save(alias_value=dict(selected.alias, **{field: value}))
    with pytest.raises(ValueError, match='SSD alias/binding'):
        m.selected_candidate(selected.output, selected.original)


def test_output_must_remain_inside_actual_owner(selected):
    with pytest.raises(ValueError, match='escapes isolated owner'):
        m.selected_candidate(selected.root.parent, selected.original)


@pytest.mark.parametrize('which', ['module', 'callback'])
def test_actual_import_must_have_both_selected_module_and_callback_source(selected, which):
    result = m.selected_candidate(selected.output, selected.original)
    module = types.SimpleNamespace(__file__=(str(m.ORIGINAL) if which == 'module' else str(m.CANDIDATE)),
        UnknownTabletopPerception=types.SimpleNamespace(_observation_measurement_request_cb=lambda: None))
    with pytest.raises(ValueError, match=('module' if which == 'module' else 'callback')):
        result.verify_import(module)


def test_runtime_cannot_claim_binding_before_actual_import_is_checked(selected):
    result = m.selected_candidate(selected.output, selected.original)
    with pytest.raises(ValueError, match='not been verified'):
        result.runtime_fields()


@pytest.mark.parametrize('enabled', [False, True])
def test_actual_child_source_observer_and_source_clock_are_consistent(monkeypatch, tmp_path, enabled):
    import time
    from simulation_validation.arrival_capture_selection import record_for_current_runtime as observer_record
    from simulation_validation.async_transport import AsyncTransport
    from simulation_validation.perception_process import PerceptionProcess
    owner = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    alias = json.loads((owner / 'storage_alias.json').read_bytes())
    manifest = json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
    assert m.MANIFEST_KEY not in manifest and 'arrival_input_capture_record' not in manifest
    selected_record = m.record_for_current_runtime(alias['physical_storage_binding'])
    expected_source = selected_record['candidate_source'] if enabled else selected_record['original_source']
    if enabled:
        rp = tmp_path / 'selected_candidate_record.json'
        rp.write_text(json.dumps(selected_record))
        rr = reference(rp)
        manifest[m.MANIFEST_KEY] = rr
        manifest['canonical_source_sha256'][rr['path']] = rr['sha256']
    observer = observer_record(alias['physical_storage_binding'], expected_source)
    op = tmp_path / 'selected_observer_record.json'
    op.write_text(json.dumps(observer))
    observed_ref = reference(op)
    manifest['arrival_input_capture_record'] = observed_ref
    manifest['canonical_source_sha256'][observed_ref['path']] = observed_ref['sha256']
    mp = tmp_path / 'selected_manifest.json'
    mp.write_text(json.dumps(manifest))
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST', str(mp))
    epoch = 1_794_407_527_643_577_084
    binding = dict(source_epoch_ns=epoch, monotonic_origin_ns=20_000_000_000)
    bus = AsyncTransport({}, epoch, task_clock_binding=binding,
        task_clock_output=tmp_path / 'parent_clock').install()
    peer = None
    try:
        peer = PerceptionProcess(bus, tmp_path / 'perception')
        before = bus.now_ns
        time.sleep(.03)
        assert bus.now_ns == before == epoch
        bus.advance(epoch + 12_000_000)
        peer.advance()
        peer.close()
        runtime = json.loads((tmp_path / 'perception/runtime.json').read_bytes())
        result = json.loads((tmp_path / 'perception/child_results.json').read_bytes())
        clock = json.loads((tmp_path / 'perception/task_clock/results.json').read_bytes())
        actual_observer = json.loads((tmp_path / 'perception/arrival_input_capture/configuration.json').read_bytes())
        assert result['failure'] is None and not result['background_failures'] and peer.process.returncode == 0
        assert runtime['source'] == expected_source and result['last_source_ns'] == epoch + 12_000_000
        assert result['physical_steps'] == 0 and runtime['hardware_connected'] is False
        assert runtime['arrival_input_capture']['record'] == observed_ref
        assert result['arrival_input_capture']['complete'] is True
        assert observer['original_source'] == expected_source
        assert actual_observer['original_node_source'] == expected_source
        assert clock['binding'] == binding and clock['simulated_elapsed_sec'] == .012
        assert clock['real_elapsed_sec'] > .03 and clock['global_host_clock_replaced'] is False
        assert '_simulation_original_unknown_tabletop_perception' in clock['bound_modules']
        assert runtime['monotonic_clock'] == 'same parent physical task clock'
        if enabled:
            field = runtime['perception_candidate']
            assert result['perception_candidate'] == field
            assert field['actual_module_source'] == field['candidate_source'] == expected_source
            assert field['original_source'] == selected_record['original_source']
            assert field['callback_code_filename'] == expected_source['path']
            assert field['record'] == rr and field['production_applied'] is False
        else:
            assert 'perception_candidate' not in runtime and 'perception_candidate' not in result
    finally:
        if peer is not None:
            peer.close()
        bus.close()
