"""Constructed packaging/boundary tests. No CUDA or physical success is inferred."""
import hashlib
import json
from pathlib import Path

import pytest

from simulation_validation.wsl_cuda_probe import load_bundle,digest,offline_guard
from simulation_validation.gpu_probe_delivery import load_artifacts,authorized


def make_kit(root):
    root.mkdir();(root/'input').mkdir();(root/'original').mkdir()
    (root/'checkpoint-rs.tar').write_bytes(b'constructed packaging fixture, not model weights')
    (root/'wsl_cuda_probe.py').write_text('# fixture only\n')
    (root/'original/graspnet_baseline_server.py').write_text('# fixture only\n')
    stamp=1794022321984507533
    payload=dict(request_id=1,snapshot_stamp_sec=stamp/1e9,stamp_sec=stamp/1e9,
        max_gripper_width_m=.05,candidate_width_tolerance_m=0.)
    (root/'input/request.json').write_text(json.dumps(payload))
    (root/'input/source.json').write_text(json.dumps(dict(stamp_ns=stamp)))
    files={str(p.relative_to(root)):digest(p) for p in root.rglob('*') if p.is_file()}
    manifest=dict(schema=1,kind='isolated_original_cuda_probe',files=files,
        cpu_fallback=False,physical_simulation=False,checkpoint_sha256=digest(root/'checkpoint-rs.tar'),
        num_points=12000,sampling_seed=0)
    (root/'gpu_probe_manifest.json').write_text(json.dumps(manifest))
    return manifest


def test_frozen_time_and_exact_bundle_are_retained(tmp_path):
    root=tmp_path/'kit';make_kit(root)
    _,payload,source=load_bundle(root)
    assert payload['snapshot_stamp_sec']==source['stamp_ns']/1e9


@pytest.mark.parametrize('change',['bytes','escape','missing','cpu','timestamp','width'])
def test_foreign_modified_or_relabeled_input_rejected(tmp_path,change):
    root=tmp_path/'kit';m=make_kit(root)
    if change=='bytes':(root/'checkpoint-rs.tar').write_bytes(b'tampered')
    elif change=='escape':
        outside=tmp_path/'outside.py';outside.write_bytes(b'foreign')
        m['files']['../outside.py']=digest(outside)
    elif change=='missing':del m['files']['original/graspnet_baseline_server.py']
    elif change=='cpu':m['cpu_fallback']=True
    else:
        p=root/'input/request.json';data=json.loads(p.read_bytes())
        if change=='timestamp':data['snapshot_stamp_sec']+=1.
        else:data['max_gripper_width_m']=.06
        p.write_text(json.dumps(data));m['files']['input/request.json']=digest(p)
    (root/'gpu_probe_manifest.json').write_text(json.dumps(m))
    with pytest.raises(ValueError):load_bundle(root)


def test_delivery_rejects_archive_replacement_and_control_flag(tmp_path):
    archive=tmp_path/'gpu-check.zip';archive.write_bytes(b'fixture')
    info=dict(schema=1,kind='explicit_WSL_CUDA_probe_delivery',auto_execute=False,
        bundle_name=archive.name,bundle_bytes=7,bundle_sha256=digest(archive))
    descriptor=tmp_path/'gpu-check.json';descriptor.write_text(json.dumps(info))
    assert load_artifacts(tmp_path)[1]==b'fixture'
    archive.write_bytes(b'changed')
    with pytest.raises(ValueError):load_artifacts(tmp_path)
    info['auto_execute']=True;descriptor.write_text(json.dumps(info))
    with pytest.raises(ValueError):load_artifacts(tmp_path)


@pytest.mark.parametrize('peer,header,expected',[
    ('192.168.26.1','Bearer '+'a'*64,True),
    ('192.168.26.129','Bearer '+'a'*64,False),
    ('192.168.26.1',None,False),
    ('192.168.26.1','Bearer '+'b'*64,False),
    ('192.168.26.1','a'*64,False),
])
def test_delivery_requires_both_windows_peer_and_exact_token(peer,header,expected):
    assert authorized(peer,header,dict(allowed_peer='192.168.26.1',bearer_token='a'*64)) is expected


def test_gpu_diagnostic_kernel_denies_network_and_robot_imports():
    # Existing outer test sandbox already forbids the same networking syscalls.
    # Installing the shipped extra filter proves it loads, not that CUDA works.
    report=offline_guard()
    assert 'connect' in report['network_syscalls_denied']
    import socket
    with pytest.raises(PermissionError):socket.socket()
    with pytest.raises(RuntimeError,match='hardware/physics'):
        __import__('pyrealsense2')
