"""Constructed selector/lifecycle contracts; no full task or physical acceptance."""
import json,os,types
from pathlib import Path
import pytest
from simulation_validation import arrival_capture_selection as m
from simulation_validation.evidence import reference

@pytest.fixture
def selected(monkeypatch,tmp_path):
    root=tmp_path/'owner';root.mkdir();original=tmp_path/'original.py';original.write_text('# original node fixture\n')
    original_ref=reference(original);binding=dict(backend='ssd',filesystem_type='ext4',filesystem_uuid='fixture-ssd')
    alias=dict(host_path=str(root),physical_storage_binding=binding,same_physical_output=True,copy_or_fallback=False,
        device=root.stat().st_dev,inode=root.stat().st_ino)
    (root/'storage_alias.json').write_text(json.dumps(alias))
    record=m.record_for_current_runtime(binding,original_ref);rp=tmp_path/'record.json';manifest=tmp_path/'manifest.json'
    def save(value=None,alias_value=None):
        rp.write_text(json.dumps(record if value is None else value));rr=reference(rp)
        canonical=dict(record['source_files']);canonical[original_ref['path']]=original_ref['sha256'];canonical[rr['path']]=rr['sha256']
        manifest.write_text(json.dumps(dict(canonical_source_sha256=canonical,arrival_input_capture_record=rr)))
        if alias_value is not None:(root/'storage_alias.json').write_text(json.dumps(alias_value))
        return rr
    save();monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(manifest));monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(root))
    monkeypatch.setenv('INTEGRATED_SANDBOX','1');monkeypatch.setenv('INTEGRATED_HOST_NET_NS','fixture-host-namespace')
    return types.SimpleNamespace(root=root,output=root/'arrival_input_capture',original=original_ref,record=record,
        record_path=rp,manifest=manifest,alias=alias,save=save)

def test_missing_manifest_is_default_off_without_output_or_module_inspection(monkeypatch,tmp_path):
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST',raising=False)
    assert m.selected_capture(tmp_path/'arrival_input_capture',None) is None
    assert not list(tmp_path.iterdir())

def test_unselected_manifest_does_not_import_observer_or_touch_output(monkeypatch,tmp_path):
    path=tmp_path/'manifest.json';path.write_text('{}');monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(path))
    monkeypatch.setattr(m.importlib,'import_module',lambda *a:pytest.fail('unselected observer imported'))
    assert m.selected_capture(tmp_path/'arrival_input_capture',None) is None
    assert not (tmp_path/'arrival_input_capture').exists()

def test_valid_explicit_record_selects_without_constructing_or_creating_output(selected):
    obj=m.selected_capture(selected.output,selected.original)
    assert isinstance(obj,m.Selection) and obj.observer is None and not selected.output.exists()

@pytest.mark.parametrize('field,value',[('schema',True),('enabled',1),('enabled',False),('kind','other'),
    ('policy','other'),('hardware_connected',True),('motion_authorized',True),('algorithm_or_clock_or_deadline_changed',True),
    ('production_files_modified',True),('observer_close_wait_budget_sec',6.),('entire_close_wall_upper_bound_claimed',True)])
def test_malformed_or_authority_expanding_record_is_rejected(selected,field,value):
    selected.save(dict(selected.record,**{field:value}))
    with pytest.raises(ValueError):m.selected_capture(selected.output,selected.original)
    assert not selected.output.exists()

def test_record_hash_or_source_binding_change_is_rejected(selected):
    selected.record_path.write_text('{}')
    with pytest.raises(ValueError):m.selected_capture(selected.output,selected.original)

def test_manifest_cannot_omit_bound_record(selected):
    value=json.loads(selected.manifest.read_text());value['canonical_source_sha256'].pop(reference(selected.record_path)['path'])
    selected.manifest.write_text(json.dumps(value))
    with pytest.raises(ValueError):m.selected_capture(selected.output,selected.original)

@pytest.mark.parametrize('field,value',[('same_physical_output',False),('copy_or_fallback',True),('inode',-1),('host_path','/different')])
def test_wrong_storage_alias_is_rejected(selected,field,value):
    selected.save(alias_value=dict(selected.alias,**{field:value}))
    with pytest.raises(ValueError):m.selected_capture(selected.output,selected.original)

def test_output_escape_and_existing_output_are_rejected(selected):
    with pytest.raises(ValueError):m.selected_capture(selected.root.parent/'arrival_input_capture',selected.original)
    selected.output.mkdir()
    with pytest.raises(ValueError):m.selected_capture(selected.output,selected.original)

def test_active_selection_requires_kernel_namespace(selected,monkeypatch):
    monkeypatch.setenv('INTEGRATED_SANDBOX','0')
    with pytest.raises(ValueError,match='kernel isolation'):m.selected_capture(selected.output,selected.original)

def test_install_and_tap_forward_same_objects_once_and_close_is_idempotent(monkeypatch,tmp_path):
    calls=[];module=object();raw=b'exact wire';description=dict(type='fixture',md5sum='fixture')
    observer=types.SimpleNamespace(observe_publication=lambda *a:calls.append(('tap',a)),close=lambda:(calls.append(('close',)) or dict(complete=True)))
    def install(*args,**kw):calls.append(('install',args,kw));return observer
    monkeypatch.setattr(m.importlib,'import_module',lambda *a:types.SimpleNamespace(install=install))
    obj=m.Selection(dict(path='fixture',sha256='fixture'),tmp_path);obj.install(module)
    obj.observe_publication('/fixture',raw,description);result=obj.close();assert obj.close() is result
    assert calls[0]==('install',(module,tmp_path),dict(enabled=True))
    assert calls[1][1][1] is raw and calls[1][1][2] is description
    assert [x[0] for x in calls]==['install','tap','close'] and result['complete'] is True
    with pytest.raises(ValueError):obj.install(module)

def test_install_failure_is_explicit_and_preserves_its_exception(monkeypatch,tmp_path):
    error=RuntimeError('install failure')
    def install(*a,**kw):raise error
    monkeypatch.setattr(m.importlib,'import_module',lambda *a:types.SimpleNamespace(install=install))
    obj=m.Selection({},tmp_path)
    with pytest.raises(RuntimeError) as got:obj.install(object())
    assert got.value is error and obj.close()['complete'] is False

def test_tap_and_close_failure_cannot_replace_existing_original_exception(tmp_path):
    obj=m.Selection({},tmp_path);error=RuntimeError('original failure')
    def broken(*args):raise ValueError('diagnostic failure')
    obj.observer=types.SimpleNamespace(observe_publication=broken,close=broken)
    with pytest.raises(RuntimeError) as got:
        try:raise error
        finally:obj.observe_publication('/fixture',b'wire',{});summary=obj.close()
    assert got.value is error and summary['complete'] is False
    assert [r['stage'] for r in summary['adapter_errors']]==['publication_tap','close']

def test_observer_incomplete_is_not_promoted_to_complete(tmp_path):
    obj=m.Selection({},tmp_path);obj.observer=types.SimpleNamespace(close=lambda:dict(complete=False,dropped_records=1))
    assert obj.close()['complete'] is False

def test_actual_selected_perception_child_installs_and_seals_without_clock_change(monkeypatch,tmp_path):
    import time
    from simulation_validation.async_transport import AsyncTransport
    from simulation_validation.perception_process import PerceptionProcess
    from std_msgs.msg import String
    from simulation_validation.isolation import WORKSPACE
    owner=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);work=owner/'wiring_selected_child';work.mkdir();alias=json.loads((owner/'storage_alias.json').read_bytes())
    source=reference(Path(WORKSPACE)/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py')
    record=m.record_for_current_runtime(alias['physical_storage_binding'],source)
    rp=work/'selected_record.json';rp.write_text(json.dumps(record));rr=reference(rp)
    manifest=json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
    manifest[m.MANIFEST_KEY]=rr;manifest['canonical_source_sha256'][rr['path']]=rr['sha256']
    mp=work/'selected_manifest.json';mp.write_text(json.dumps(manifest));monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(mp))
    bus=AsyncTransport({},1793970213140278091).install();peer=None
    try:
        peer=PerceptionProcess(bus,work/'perception');seen=[]
        bus.subscriber('/perception/unknown/detector_status',String,lambda msg:seen.append(msg.data));bus.start_async()
        bus.advance(bus.now_ns+123456789);peer.advance();bus.set_parameter('/grasp/near_field_active',True)
        deadline=time.monotonic()+2.
        while not seen and time.monotonic()<deadline:time.sleep(.01)
        assert seen;peer.close()
        result=json.loads((work/'perception/child_results.json').read_bytes())
        runtime=json.loads((work/'perception/runtime.json').read_bytes())
        assert result['failure'] is None and result['last_source_ns']==bus.now_ns
        assert result['arrival_input_capture']['record']==rr and result['arrival_input_capture']['complete'] is True
        assert runtime['arrival_input_capture']['installed'] is True and peer.process.returncode==0
        assert result['physical_steps']==0 and runtime['opencv_threads']==1
    finally:
        if peer:peer.close()
        bus.close()
