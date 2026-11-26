"""Actual NPZ format/readback tests with explicitly Mock activation metadata."""
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace as NS
import zipfile

import numpy as np
import pytest

from . import sensor_stream as streams
from . import sensor_stream_codec_policy as codec
from .evidence import reference
from .test_sensor_stream import packet
from .unknown_packet import load_packet


def dump(path,value):path.write_text(json.dumps(value,sort_keys=True,indent=2)+'\n')


@pytest.fixture
def selected(tmp_path,monkeypatch):
    root=tmp_path/'output';root.mkdir();implementation=tmp_path/'implementation';implementation.mkdir()
    for name in codec.SOURCE_NAMES:
        (implementation/name).write_bytes((Path(codec.__file__).parent/name).read_bytes())
    monkeypatch.setattr(codec,'SOURCE_DIRECTORY',implementation)
    binding=dict(backend='ssd',filesystem_type='ext4',filesystem_uuid='explicit-mock-codec-ssd')
    dump(root/'storage_alias.json',dict(host_path=str(root),physical_storage_binding=binding,
        device=root.stat().st_dev,inode=root.stat().st_ino,same_physical_output=True,copy_or_fallback=False))
    record=codec.record_for_current_runtime(binding);rp=tmp_path/'record.json';mp=tmp_path/'manifest.json'
    def refresh():
        dump(rp,record);dump(mp,dict(canonical_source_sha256=dict(record['source_files'],
            **{str(rp):reference(rp)['sha256']}),sensor_stream_codec_record=reference(rp)))
    refresh()
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(mp))
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(root))
    monkeypatch.setenv('INTEGRATED_SANDBOX','1');monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[explicit-mock-host]')
    original=os.readlink
    monkeypatch.setattr(codec.os,'readlink',lambda p,*a,**k:'net:[explicit-mock-private]'
        if str(p)=='/proc/self/ns/net' else original(p,*a,**k))
    return NS(root=root,implementation=implementation,record=record,record_path=rp,manifest_path=mp,refresh=refresh)


def test_default_off_retains_original_archive_and_metrics(monkeypatch,tmp_path):
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST',raising=False)
    monkeypatch.delenv('SIMULATION_VALIDATION_OUTPUT',raising=False)
    s=streams.SensorStream(tmp_path/'stream','mujoco-test');value=packet(0.)
    assert s.codec is None and s.append(value,simulation_time=0.,cycle=0,frame_index=0) is None
    expected=tmp_path/'expected.npz';np.savez_compressed(expected,**value[0])
    assert expected.read_bytes()==(s.directory/'frame_000000/sensor.npz').read_bytes()
    assert 'storage_codec' not in s.metrics() and not (s.directory/'codec_events.jsonl').exists()


def test_manifest_without_codec_selection_does_not_activate(monkeypatch,tmp_path):
    p=tmp_path/'manifest.json';dump(p,dict(canonical_source_sha256={}))
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(p));monkeypatch.delenv('INTEGRATED_SANDBOX',raising=False)
    assert codec.selected_policy() is None


@pytest.mark.parametrize('key,value',[('schema',True),('schema',2),('kind','other'),('policy','other'),
    ('compression_level',0),('compression_level',6),('compression_level',True),('compression_level',1.0),
    ('hardware_connected',True),('production_files_modified',True),('extra',0)])
def test_only_exact_selected_level_one_record_is_supported(selected,key,value):
    selected.record[key]=value;selected.refresh()
    with pytest.raises(ValueError):codec.selected_policy()


@pytest.mark.parametrize('fault',['record_unbound','source_unbound','source_changed','numpy_changed',
    'alias_changed','host_namespace','hardlink_policy_also_selected'])
def test_kernel_source_stack_storage_binding_required_at_startup(selected,monkeypatch,fault):
    if fault in ('record_unbound','source_unbound','hardlink_policy_also_selected'):
        m=json.loads(selected.manifest_path.read_bytes())
        if fault=='hardlink_policy_also_selected':m['sensor_stream_storage_record']=reference(selected.record_path)
        else:del m['canonical_source_sha256'][str(selected.record_path) if fault=='record_unbound'
            else next(iter(selected.record['source_files']))]
        dump(selected.manifest_path,m)
    elif fault=='source_changed':
        p=selected.implementation/'sensor_stream.py';p.write_bytes(p.read_bytes()+b'\n')
    elif fault=='numpy_changed':selected.record['numerical_stack']['numpy_version']='other';selected.refresh()
    elif fault=='alias_changed':
        p=selected.root/'storage_alias.json';m=json.loads(p.read_bytes());m['inode']+=1;dump(p,m)
    else:monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[explicit-mock-private]')
    with pytest.raises(ValueError):codec.selected_policy()


@pytest.mark.parametrize('layout',['ordinary','fortran','sliced','big_endian','float32','negative_zero','array_like','textured'])
def test_level_one_preserves_uncompressed_numpy_members_and_every_packet_bit(selected,layout):
    value=packet(0.);arrays=value[0]
    if layout=='fortran':arrays['T_base_camera_link']=np.asfortranarray(arrays['T_base_camera_link'])
    elif layout=='sliced':arrays['depth_raw']=np.arange(12,dtype=np.uint16).reshape(2,6)[:,::2]
    elif layout=='big_endian':arrays['joint_positions']=arrays['joint_positions'].astype('>f8')
    elif layout=='float32':arrays['T_tool_camera_link']=arrays['T_tool_camera_link'].astype(np.float32)
    elif layout=='negative_zero':arrays['T_base_camera_link'][0,3]=-0.
    elif layout=='array_like':arrays['joint_positions']=arrays['joint_positions'].tolist()
    elif layout=='textured':arrays['color_bgr']=np.random.RandomState(12).randint(0,256,(2,3,3)).astype(np.uint8)
    expected=selected.root/'original.npz';np.savez_compressed(expected,**arrays)
    s=streams.SensorStream(selected.root/'public_sensor_stream','mujoco-test')
    s.append(value,simulation_time=0.,cycle=0,frame_index=0)
    actual=s.directory/'frame_000000/sensor.npz';meta,restored=load_packet(actual.parent)
    assert tuple(restored)==tuple(arrays)
    for key,value_array in arrays.items():
        v=np.asarray(value_array);assert restored[key].dtype==v.dtype and restored[key].shape==v.shape
        assert restored[key].tobytes(order='C')==v.tobytes(order='C')
    with zipfile.ZipFile(expected) as a,zipfile.ZipFile(actual) as b:
        assert a.namelist()==b.namelist()
        for member in a.namelist():
            assert a.read(member)==b.read(member)
            x,y=a.getinfo(member),b.getinfo(member)
            assert (x.filename,x.date_time,x.compress_type,x.CRC,x.file_size)==(y.filename,y.date_time,y.compress_type,y.CRC,y.file_size)
    assert {k:v for k,v in meta.items() if k!='arrays_sha256'}==value[1]
    assert meta['arrays_sha256']==reference(actual)['sha256']
    assert s.metrics()['storage_codec']['frames']==1


def test_original_and_derived_logical_packets_each_keep_original_readback(selected,monkeypatch):
    seen=[];original=streams.load_packet
    monkeypatch.setattr(streams,'load_packet',lambda p:seen.append(Path(p)) or original(p))
    a=streams.SensorStream(selected.root/'public_sensor_stream','mujoco-test')
    b=streams.SensorStream(selected.root/'derived_sensor_stream','mujoco-test')
    for i in range(2):
        v=packet(float(i));a.append(v,simulation_time=float(i),cycle=0,frame_index=i)
        changed=deepcopy(v);changed[0]['depth_raw'][0,0]+=1
        b.append(changed,simulation_time=float(i),cycle=0,frame_index=i)
    assert len(seen)==4
    assert len(list(streams.load_stream(a.directory)))==len(list(streams.load_stream(b.directory)))==2
    assert all((a.directory/f'frame_{i:06d}/sensor.npz').stat().st_ino!=
               (b.directory/f'frame_{i:06d}/sensor.npz').stat().st_ino for i in range(2))
    for stream in (a,b):
        events=stream.directory/'codec_events.jsonl';metric=stream.metrics()['storage_codec']
        assert metric['events']==reference(events)
        records=[json.loads(x) for x in events.read_text().splitlines()]
        assert [x['frame_index'] for x in records]==[0,1]
        assert all(x['required_packet_readback_completed'] and x['algorithm_array_bytes_unchanged']
            and not x['source_stamps_changed'] and x['physical_steps']==0 for x in records)


@pytest.mark.parametrize('target',['numpy_writer','zip_writer','zlib_writer'])
def test_runtime_callable_replacement_refuses_before_write(selected,monkeypatch,target):
    s=streams.SensorStream(selected.root/'stream','mujoco-test')
    if target=='numpy_writer':monkeypatch.setattr(np.lib.format,'write_array',lambda *a,**k:None)
    elif target=='zip_writer':
        class Replacement(zipfile.ZipFile):pass
        monkeypatch.setattr(zipfile,'ZipFile',Replacement)
    else:monkeypatch.setattr(codec.zlib,'compressobj',lambda *a,**k:None)
    with pytest.raises(ValueError,match='active codec writer changed'):
        s.append(packet(0.),simulation_time=0.,cycle=0,frame_index=0)
    assert not (s.directory/'frames.jsonl').exists()


@pytest.mark.parametrize('fault',['array','metadata','order','original_exception'])
def test_required_readback_rejection_or_mismatch_never_creates_completion_event(selected,monkeypatch,fault):
    s=streams.SensorStream(selected.root/'stream','mujoco-test');original=streams.load_packet
    rejection=ValueError('declared unchanged original loader rejection')
    def altered(path):
        if fault=='original_exception':raise rejection
        meta,arrays=original(path)
        if fault=='array':arrays['depth_raw'][0,0]+=1
        elif fault=='metadata':meta['stamp_ns']+=1
        else:arrays=dict(reversed(list(arrays.items())))
        return meta,arrays
    monkeypatch.setattr(streams,'load_packet',altered)
    with pytest.raises(ValueError) as caught:s.append(packet(0.),simulation_time=0.,cycle=0,frame_index=0)
    if fault=='original_exception':assert caught.value is rejection
    assert not (s.directory/'frames.jsonl').exists() and not (s.directory/'codec_events.jsonl').exists()


@pytest.mark.parametrize('fault',['private_field','wrong_depth_dtype','invalid_transform','wrong_run'])
def test_unchanged_packet_contract_still_refuses_invalid_inputs(selected,fault):
    s=streams.SensorStream(selected.root/'stream','mujoco-test');value=packet(0.)
    if fault=='private_field':value[0]['object_pose']=np.eye(4)
    elif fault=='wrong_depth_dtype':value[0]['depth_raw']=value[0]['depth_raw'].astype(np.float32)
    elif fault=='invalid_transform':value[0]['T_base_camera_link'][3,0]=1.
    else:value[1]['run_id']='other'
    with pytest.raises(ValueError):s.append(value,simulation_time=0.,cycle=0,frame_index=0)
    assert not (s.directory/'frames.jsonl').exists()


def test_codec_destination_must_remain_in_actual_verified_output(selected,tmp_path):
    policy=codec.selected_policy();outside=tmp_path/'outside';outside.mkdir()
    with pytest.raises(ValueError,match='destination escapes'):
        policy.write_npz(outside/'sensor.npz',packet(0.)[0])
    assert not (outside/'sensor.npz').exists()


def test_codec_does_not_replace_an_existing_archive(selected):
    policy=codec.selected_policy();directory=selected.root/'frame';directory.mkdir()
    p=directory/'sensor.npz';p.write_bytes(b'preexisting evidence')
    with pytest.raises(FileExistsError):policy.write_npz(p,packet(0.)[0])
    assert p.read_bytes()==b'preexisting evidence'
