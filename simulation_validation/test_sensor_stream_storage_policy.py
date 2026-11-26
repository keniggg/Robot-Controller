"""Real files/hardlinks with explicit Mock selection metadata; no physics."""
from copy import deepcopy
from dataclasses import replace
import errno
import functools
import json
import os
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from . import sensor_stream as stream_module
from . import sensor_stream_storage_policy as policy
from .evidence import reference
from .test_sensor_stream import packet
from .unknown_packet import load_packet


def dump(path,value):
    path.write_text(json.dumps(value,sort_keys=True,indent=2)+'\n')


@pytest.fixture
def selected(tmp_path,monkeypatch):
    root=tmp_path/'output';root.mkdir();implementation=tmp_path/'implementation';implementation.mkdir()
    for name in policy.SOURCE_NAMES:
        (implementation/name).write_bytes((Path(policy.__file__).parent/name).read_bytes())
    monkeypatch.setattr(policy,'SOURCE_DIRECTORY',implementation)
    binding=dict(backend='ssd',filesystem_type='ext4',filesystem_uuid='explicit-mock-ssd-identity')
    dump(root/'storage_alias.json',dict(host_path=str(root),physical_storage_binding=binding,
        device=root.stat().st_dev,inode=root.stat().st_ino,same_physical_output=True,copy_or_fallback=False))
    record=policy.record_for_current_runtime(binding)
    rp=tmp_path/'record.json';mp=tmp_path/'manifest.json'
    def refresh():
        dump(rp,record)
        dump(mp,dict(canonical_source_sha256=dict(record['source_files'],**{str(rp):reference(rp)['sha256']}),
            sensor_stream_storage_record=reference(rp)))
    refresh()
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(mp))
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(root))
    monkeypatch.setenv('INTEGRATED_SANDBOX','1')
    monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[explicit-mock-host]')
    original=os.readlink
    monkeypatch.setattr(policy.os,'readlink',lambda p,*a,**k:'net:[explicit-mock-private]'
        if str(p)=='/proc/self/ns/net' else original(p,*a,**k))
    return NS(root=root,implementation=implementation,record=record,record_path=rp,
              manifest_path=mp,refresh=refresh)


def streams(c):
    return (stream_module.SensorStream(c.root/'public_sensor_stream','mujoco-test'),
            stream_module.SensorStream(c.root/'derived_sensor_stream','mujoco-test'))


def original(c):
    a,b=streams(c);value=packet(0.)
    proof=a.append(value,simulation_time=0.,cycle=0,frame_index=0)
    assert proof is not None
    return a,b,value,proof


def paths(a,b,index=0):
    return (a.directory/f'frame_{index:06d}'/'sensor.npz',b.directory/f'frame_{index:06d}'/'sensor.npz')


def test_default_off_does_not_read_output_or_create_reuse_audit(monkeypatch,tmp_path):
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST',raising=False)
    monkeypatch.delenv('SIMULATION_VALIDATION_OUTPUT',raising=False)
    a=stream_module.SensorStream(tmp_path/'stream','mujoco-test')
    assert a.append(packet(0.),simulation_time=0.,cycle=0,frame_index=0,reuse_archive=object()) is None
    assert 'storage_policy' not in a.metrics()
    assert not (a.directory/'storage_reuse.jsonl').exists()
    assert len(list(stream_module.load_stream(a.directory)))==1


def test_manifest_without_selection_is_default_off(monkeypatch,tmp_path):
    p=tmp_path/'source.json';dump(p,{'canonical_source_sha256':{}})
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(p));monkeypatch.delenv('INTEGRATED_SANDBOX',raising=False)
    assert policy.selected_policy() is None


@pytest.mark.parametrize('key,value',[('schema',True),('schema',2),('kind','other'),('policy','other'),
    ('hardware_connected',True),('production_files_modified',True),('extra',0)])
def test_invalid_selection_record_never_activates(selected,key,value):
    selected.record[key]=value;selected.refresh()
    with pytest.raises(ValueError):policy.selected_policy()


@pytest.mark.parametrize('fault',['unbound_record','unbound_source','wrong_numpy','wrong_alias','host_namespace'])
def test_source_stack_storage_and_kernel_binding_remain_required(selected,monkeypatch,fault):
    if fault.startswith('unbound'):
        m=json.loads(selected.manifest_path.read_bytes())
        del m['canonical_source_sha256'][str(selected.record_path) if fault=='unbound_record'
            else next(iter(selected.record['source_files']))]
        dump(selected.manifest_path,m)
    elif fault=='wrong_numpy':
        selected.record['numerical_stack']['numpy_version']='not-the-current-version';selected.refresh()
    elif fault=='wrong_alias':
        d=json.loads((selected.root/'storage_alias.json').read_bytes());d['inode']+=1;dump(selected.root/'storage_alias.json',d)
    else:
        monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[explicit-mock-private]')
    with pytest.raises(ValueError):policy.selected_policy()


def test_exact_same_capture_reuses_real_inode_and_every_byte_but_keeps_two_readbacks(selected,monkeypatch):
    readbacks=[];real=stream_module.load_packet
    monkeypatch.setattr(stream_module,'load_packet',lambda p:readbacks.append(Path(p)) or real(p))
    a,b,value,proof=original(selected)
    b.append(deepcopy(value),simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b)
    assert src.stat().st_ino==dst.stat().st_ino and src.stat().st_nlink==2
    assert src.read_bytes()==dst.read_bytes()
    assert src.with_name('sensor.json').read_bytes()==dst.with_name('sensor.json').read_bytes()
    assert readbacks==[src.parent,dst.parent]
    assert 'arrays_sha256' not in value[1]
    assert b.metrics()['storage_policy']['reused']==1
    assert b.metrics()['storage_policy']['materialized']==0
    rows=list(stream_module.load_stream(b.directory))
    assert rows[0][1]['stamp_ns']==value[1]['stamp_ns']
    assert policy.array_identity(rows[0][2])==policy.array_identity(value[0])
    log=json.loads((b.directory/'storage_reuse.jsonl').read_text())
    assert log['mode']=='same_capture_hardlink' and log['required_packet_readback_completed']
    assert log['original_archive']==reference(src) and log['archive']==reference(dst)


@pytest.mark.parametrize('key',['color_bgr','depth_raw','joint_positions','T_base_camera_link','T_tool_camera_link'])
def test_any_changed_sensor_array_materializes_without_alias(selected,key):
    a,b,value,proof=original(selected);changed=deepcopy(value)
    if key.startswith('T_'):changed[0][key][0,3]+=.001
    else:changed[0][key].flat[0]+=1
    b.append(changed,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b);assert src.stat().st_ino!=dst.stat().st_ino
    assert policy.array_identity(load_packet(dst.parent)[1])==policy.array_identity(changed[0])
    assert b.metrics()['storage_policy']['fallback_reasons']=={'changed_sensor_packet':1}


@pytest.mark.parametrize('key',['stamp_ns','sequence','camera'])
def test_changed_capture_metadata_is_not_reused(selected,key):
    a,b,value,proof=original(selected);changed=deepcopy(value)
    if key=='camera':changed[1][key]['fx']+=.01
    else:changed[1][key]+=1
    b.append(changed,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b);assert src.stat().st_ino!=dst.stat().st_ino
    assert load_packet(dst.parent)[0][key]==changed[1][key]


def test_equal_values_with_different_npy_memory_order_do_not_reuse_container_bytes(selected):
    a,b,value,proof=original(selected);changed=deepcopy(value)
    changed[0]['T_base_camera_link']=np.asfortranarray(changed[0]['T_base_camera_link'])
    assert np.array_equal(changed[0]['T_base_camera_link'],value[0]['T_base_camera_link'])
    b.append(changed,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b);assert src.stat().st_ino!=dst.stat().st_ino and src.read_bytes()!=dst.read_bytes()


@pytest.mark.parametrize('fault',['foreign_proof','different_frame','different_parent','writer_changed'])
def test_uncertain_provenance_uses_original_materialization(selected,monkeypatch,fault):
    a,b,value,proof=original(selected);index=0
    if fault=='foreign_proof':proof=object()
    elif fault=='different_frame':index=1
    elif fault=='different_parent':
        other=selected.root/'other';other.mkdir();b=stream_module.SensorStream(other/'derived_sensor_stream','mujoco-test')
    else:
        real=np.savez_compressed
        @functools.wraps(real)
        def another_callable(*a,**k):return real(*a,**k)
        monkeypatch.setattr(np,'savez_compressed',another_callable)
    b.append(value,simulation_time=0.,cycle=0,frame_index=index,reuse_archive=proof)
    src=a.directory/'frame_000000/sensor.npz';dst=b.directory/f'frame_{index:06d}'/'sensor.npz'
    assert src.stat().st_ino!=dst.stat().st_ino and load_packet(dst.parent)[0]['stamp_ns']==value[1]['stamp_ns']


@pytest.mark.parametrize('fault',['bytes','inode','mtime','metadata','symlink','parent_symlink'])
def test_changed_sealed_source_is_hard_failure_not_fallback(selected,fault):
    a,b,value,proof=original(selected);src=a.directory/'frame_000000/sensor.npz'
    if fault=='bytes':src.write_bytes(b'changed closed source')
    elif fault=='inode':
        raw=src.read_bytes();src.unlink();src.write_bytes(raw)
    elif fault=='mtime':os.utime(src,ns=(src.stat().st_atime_ns,src.stat().st_mtime_ns+1_000_000))
    elif fault=='metadata':src.with_name('sensor.json').write_text('{}')
    elif fault=='symlink':
        saved=src.with_name('retained.npz');src.rename(saved);src.symlink_to(saved)
    else:
        saved=src.parent.with_name('retained_frame');src.parent.rename(saved)
        src.parent.symlink_to(saved,target_is_directory=True)
    with pytest.raises((ValueError,OSError)):
        b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    assert not (b.directory/'frames.jsonl').exists()


@pytest.mark.parametrize('error',[errno.EXDEV,errno.EPERM,errno.EOPNOTSUPP])
def test_unsupported_hardlink_falls_back_to_original_compression(selected,monkeypatch,error):
    a,b,value,proof=original(selected)
    def unsupported(*a,**k):raise OSError(error,'declared unsupported hardlink')
    monkeypatch.setattr(policy.os,'link',unsupported)
    b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b);assert src.stat().st_ino!=dst.stat().st_ino and src.read_bytes()==dst.read_bytes()
    assert b.metrics()['storage_policy']['fallback_reasons']=={f'hardlink_unsupported_{error}':1}


def test_cross_device_precheck_never_attempts_a_link(selected,monkeypatch):
    a,b,value,proof=original(selected);b.storage_policy.device+=1
    monkeypatch.setattr(policy.os,'link',lambda *a,**k:pytest.fail('cross-device alias attempted'))
    b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    src,dst=paths(a,b);assert src.stat().st_ino!=dst.stat().st_ino
    assert b.metrics()['storage_policy']['fallback_reasons']=={'different_filesystem':1}


@pytest.mark.parametrize('fault',['bytes_after_link','path_swap_before_link'])
def test_link_race_is_detected_and_only_new_destination_alias_removed(selected,monkeypatch,fault):
    a,b,value,proof=original(selected);src=a.directory/'frame_000000/sensor.npz';real=os.link
    def race(*args,**kwargs):
        if fault=='path_swap_before_link':
            saved=src.with_name('retained.npz');raw=src.read_bytes();src.rename(saved);src.write_bytes(raw)
        real(*args,**kwargs)
        if fault=='bytes_after_link':src.write_bytes(b'declared concurrent mutation')
    monkeypatch.setattr(policy.os,'link',race)
    with pytest.raises(ValueError):b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    assert src.exists()
    destination=b.directory/'frame_000000/sensor.npz'
    if fault=='bytes_after_link':assert not destination.exists()
    else:
        assert destination.exists() and destination.stat().st_ino==src.stat().st_ino
        assert destination.stat().st_ino!=proof.file_identity[1]
    assert not (b.directory/'frames.jsonl').exists()


def test_cleanup_preserves_a_concurrently_replaced_destination(selected,monkeypatch):
    a,b,value,proof=original(selected);real=os.link;kept={}
    def race(*args,**kwargs):
        real(*args,**kwargs)
        destination=b.directory/'frame_000000/sensor.npz'
        destination.unlink();destination.write_bytes(b'concurrent replacement evidence')
        kept['inode']=destination.stat().st_ino
    monkeypatch.setattr(policy.os,'link',race)
    with pytest.raises(ValueError,match='destination does not name the verified source'):
        b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    destination=b.directory/'frame_000000/sensor.npz'
    assert destination.stat().st_ino==kept['inode']
    assert destination.read_bytes()==b'concurrent replacement evidence'
    assert not (b.directory/'frames.jsonl').exists()


@pytest.mark.parametrize('fault',['record','manifest','source'])
def test_selected_authority_mutation_is_rejected_before_reuse(selected,fault):
    a,b,value,proof=original(selected)
    p={'record':selected.record_path,'manifest':selected.manifest_path,
       'source':selected.implementation/'sensor_stream.py'}[fault]
    p.write_bytes(p.read_bytes()+b'\n')
    with pytest.raises(ValueError):b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    assert not (b.directory/'frame_000000/sensor.npz').exists()


def test_original_destination_readback_cannot_be_skipped(selected,monkeypatch):
    a,b,value,proof=original(selected);real=stream_module.load_packet;seen=[]
    def reject(directory):
        seen.append(Path(directory))
        if Path(directory).parent==b.directory:raise ValueError('declared destination readback rejection')
        return real(directory)
    monkeypatch.setattr(stream_module,'load_packet',reject)
    with pytest.raises(ValueError,match='destination readback rejection'):
        b.append(value,simulation_time=0.,cycle=0,frame_index=0,reuse_archive=proof)
    assert seen==[b.directory/'frame_000000'] and not (b.directory/'frames.jsonl').exists()


def test_zero_noise_same_bytes_can_reuse_without_a_hardcoded_frame_window(selected):
    a,b=streams(selected)
    for i in range(2):
        value=packet(float(i));proof=a.append(value,simulation_time=float(i),cycle=0,frame_index=i)
        b.append(value,simulation_time=float(i),cycle=0,frame_index=i,reuse_archive=proof)
    assert b.metrics()['storage_policy']['reused']==2
    assert len(list(stream_module.load_stream(b.directory)))==2
