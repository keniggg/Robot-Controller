"""DRAFT constructed file-contract regressions; no physics/grasp acceptance.

Apply only to an isolated copy after source review. Not executed by its author.
"""
import errno
import json

import numpy as np
import pytest

from . import sensor_stream as module
from .sensor_fault import SensorFault
from .sensor_stream import SensorStream
from .test_sensor_stream import packet
from .unknown_packet import load_packet


def append(stream, value, frame=0, **kwargs):
    return stream.append(value, simulation_time=value[1]['simulation_time_sec'],
                         cycle=0, frame_index=frame, **kwargs)


def streams(tmp_path, value=None, frame=0):
    public = SensorStream(tmp_path/'public_sensor_stream', 'mujoco-test')
    derived = SensorStream(tmp_path/'derived_sensor_stream', 'mujoco-test')
    value = packet(1.) if value is None else value
    seal = append(public, value, frame, seal=True)
    return public, derived, value, seal


def archive(stream, frame=0):
    return stream.directory/('frame_%06d' % frame)/'sensor.npz'


def same_inode(left, right):
    return (left.stat().st_dev, left.stat().st_ino) == (right.stat().st_dev, right.stat().st_ino)


def assert_packet_bytes(stream, expected, frame=0):
    meta, actual = load_packet(archive(stream, frame).parent)
    assert {k:v for k,v in meta.items() if k != 'arrays_sha256'} == expected[1]
    for key, value in expected[0].items():
        assert actual[key].dtype == value.dtype and actual[key].shape == value.shape
        assert actual[key].tobytes(order='C') == value.tobytes(order='C')


def test_default_return_schema_and_seal_retain_original_readback_without_second_decode(tmp_path, monkeypatch):
    ordinary = SensorStream(tmp_path/'ordinary', 'mujoco-test')
    assert append(ordinary, packet(1.)) is None
    assert 'same_frame_npz_reuse' not in ordinary.metrics()
    decoded = []
    original = module.load_packet
    def counted(directory):
        result = original(directory)  # Real checker, never a fabricated return.
        decoded.append(result)
        return result
    monkeypatch.setattr(module, 'load_packet', counted)
    public, derived, value, seal = streams(tmp_path)
    assert len(decoded) == 1 and seal.arrays is decoded[0][1]
    assert not seal.arrays['depth_raw'].flags.writeable
    assert value[0]['depth_raw'].flags.writeable
    assert append(derived, value, reuse_from=seal) is None
    assert len(decoded) == 2  # Exactly one original readback per append.
    assert same_inode(archive(public), archive(derived))
    assert_packet_bytes(derived, value)
    assert public.directory.joinpath('frames.jsonl').read_bytes() != derived.directory.joinpath('frames.jsonl').read_bytes()
    assert derived.metrics()['same_frame_npz_reuse'] == dict(completed_attempts=1,reused=1,original_compression_fallbacks=0)


def test_real_fault_inactive_frame_keeps_independent_receipt_and_derived_packet(tmp_path):
    config = tmp_path/'fault.json'
    config.write_text(json.dumps(dict(schema=1,kind='uncalibrated_depth_stress',seed=20261106,
        gaussian_sigma_m=0.,dropout_fraction=.5,active_until_frame=1)))
    public, derived, value, seal = streams(tmp_path, frame=1)
    fault = SensorFault(config,tmp_path/'sensor_fault','mujoco-test')
    actual = fault.apply(value,1)
    append(derived, actual,1,reuse_from=seal)
    assert same_inode(archive(public,1), archive(derived,1))
    assert_packet_bytes(derived, actual,1)
    receipt = json.loads((tmp_path/'sensor_fault/events.jsonl').read_text())
    assert receipt['frame_index'] == 1 and receipt['stress_active'] is False
    assert receipt['source_stamp_ns'] == value[1]['stamp_ns']
    assert public.directory.joinpath('frames.jsonl').exists() and derived.directory.joinpath('frames.jsonl').exists()


@pytest.mark.parametrize('key', sorted(module.ARRAY_KEYS))
def test_one_changed_byte_in_any_array_never_reuses_or_overwrites_derived(tmp_path,key):
    public, derived, value, seal = streams(tmp_path)
    altered = ({k:v.copy() for k,v in value[0].items()}, dict(value[1]))
    offset = 24 if key.startswith('T_') else 0  # Transform translation, preserving original validator.
    altered[0][key].view(np.uint8).reshape(-1)[offset] ^= 1
    append(derived,altered,reuse_from=seal)
    assert not same_inode(archive(public), archive(derived))
    assert_packet_bytes(derived,altered)


@pytest.mark.parametrize('field',['sequence','stamp_ns'])
def test_same_pixels_different_source_identity_never_reuses(tmp_path,field):
    public, derived, value, seal = streams(tmp_path)
    altered = (value[0],dict(value[1])); altered[1][field] += 1
    append(derived,altered,reuse_from=seal)
    assert not same_inode(archive(public), archive(derived))
    assert_packet_bytes(derived,altered)


@pytest.mark.parametrize('change',['different_frame','dtype','negative_zero','shape'])
def test_frame_dtype_shape_and_c_bytes_are_distinct_contracts(tmp_path,change):
    public, derived, value, seal = streams(tmp_path)
    altered = ({k:v.copy() for k,v in value[0].items()},dict(value[1])); frame=0
    if change == 'different_frame': frame=1
    elif change == 'dtype': altered[0]['joint_positions']=altered[0]['joint_positions'].astype(np.float32)
    elif change == 'negative_zero': altered[0]['T_base_camera_link'][0,3]=-0.
    else: altered[0]['joint_positions']=altered[0]['joint_positions'].reshape(2,3)
    if change == 'shape':
        with pytest.raises(ValueError): append(derived,altered,frame,reuse_from=seal)
        assert not (derived.directory/'frames.jsonl').exists()
    else:
        append(derived,altered,frame,reuse_from=seal)
        assert not same_inode(archive(public), archive(derived,frame))
        assert_packet_bytes(derived,altered,frame)


def test_prior_frame_seal_is_obsolete_even_when_pixels_repeat(tmp_path):
    public, derived, value, seal = streams(tmp_path)
    append(public,packet(2.),1,seal=True)
    with pytest.raises(ValueError,match='no longer current'):
        append(derived,value,reuse_from=seal)
    assert not (derived.directory/'frames.jsonl').exists()


@pytest.mark.parametrize('tamper',['source_bytes','symlink'])
def test_invalid_source_fails_closed_instead_of_silently_compressing(tmp_path,tamper):
    public, derived, value, seal = streams(tmp_path)
    source=archive(public)
    if tamper == 'source_bytes': source.write_bytes(b'changed')
    else:
        outside=tmp_path/'outside.npz'; outside.write_bytes(source.read_bytes())
        source.unlink(); source.symlink_to(outside)
    with pytest.raises(ValueError): append(derived,value,reuse_from=seal)
    assert not (derived.directory/'frames.jsonl').exists()


def test_exdev_uses_original_compression_and_original_checker(tmp_path,monkeypatch):
    public, derived, value, seal = streams(tmp_path)
    def unsupported(*args,**kwargs): raise OSError(errno.EXDEV,'constructed cross-filesystem link')
    monkeypatch.setattr(module.os,'link',unsupported)
    append(derived,value,reuse_from=seal)
    assert not same_inode(archive(public),archive(derived))
    assert_packet_bytes(derived,value)
    assert derived.metrics()['same_frame_npz_reuse'] == dict(completed_attempts=1,reused=0,original_compression_fallbacks=1)


def test_source_change_during_link_never_publishes_success(tmp_path,monkeypatch):
    public, derived, value, seal = streams(tmp_path)
    original_link=module.os.link
    def changed(source,target,**kwargs):
        original_link(source,target,**kwargs)
        source.write_bytes(b'constructed mutation after link')
    monkeypatch.setattr(module.os,'link',changed)
    with pytest.raises(ValueError,match='changed during link'):
        append(derived,value,reuse_from=seal)
    assert not (derived.directory/'frames.jsonl').exists()


def test_existing_target_is_never_overwritten(tmp_path):
    public, derived, value, seal = streams(tmp_path)
    target=archive(derived); target.parent.mkdir(); target.write_bytes(b'existing')
    with pytest.raises(FileExistsError): append(derived,value,reuse_from=seal)
    assert target.read_bytes() == b'existing'
