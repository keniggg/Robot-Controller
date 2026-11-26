"""Constructed trust/activation tests; no Windows, CUDA or physics execution."""
import io
import json
from pathlib import Path
import zipfile

import pytest

from simulation_validation.gpu_wire import dumps,sha
from simulation_validation.gpu_windows_watch import CODE,checked_activation,remaining_lifetime,wsl_prepare


def package(sid, runtime=None):
    root=Path(__file__).parent
    files={n:(root/n).read_bytes() for n in CODE}
    files['README.txt']=b'locally reviewed adapters'
    files['session_public.json']=dumps(dict(schema=1,kind='isolated_simulation_cuda_channel',
        session_id=sid,expected_runtime=runtime or {'extension_sha256':'qualified'},
        cpu_fallback=False,hardware_connected=False,max_predictions=32,source_manifest_sha256='source-'+sid))
    return files


def delivery(files,sid,extra=None):
    hashes={n:sha(v) for n,v in files.items()}
    manifest=dumps(dict(schema=1,kind='simulation_cuda_link_adapters',session_id=sid,auto_execute=False,
        files=hashes,source_manifest_sha256=json.loads(files['session_public.json'])['source_manifest_sha256']))
    buf=io.BytesIO()
    with zipfile.ZipFile(buf,'w') as z:
        for n,v in dict(files,**{'gpu_link_manifest.json':manifest}).items():z.writestr(n,v)
        if extra:z.writestr(extra,b'bad')
    raw=buf.getvalue()
    return dict(schema=1,kind='simulation_cuda_link_adapters_delivery',session_id=sid,auto_execute=False,
        viewer_modified=False,weights_included=False,physical_steps=0,bundle_sha256=sha(raw),
        bundle_bytes=len(raw),manifest_sha256=sha(manifest),files=hashes),raw,manifest


@pytest.fixture
def trusted(tmp_path):
    sid='gpu-'+'a'*32;files=package(sid);_,_,manifest=delivery(files,sid)
    for n,v in dict(files,**{'gpu_link_manifest.json':manifest}).items():(tmp_path/n).write_bytes(v)
    return tmp_path


def test_new_session_data_reuses_only_installed_executables(trusted):
    sid='gpu-'+'b'*32;meta,raw,_=delivery(package(sid),sid)
    found,files=checked_activation(meta,raw,trusted)
    assert found==sid
    for name in CODE:assert files[name]==(trusted/name).read_bytes()


def test_changed_remote_code_requires_review_even_with_consistent_remote_hashes(trusted):
    sid='gpu-'+'b'*32;files=package(sid);files['gpu_wsl_worker.py']+=b'\n# remotely changed\n'
    meta,raw,_=delivery(files,sid)
    with pytest.raises(ValueError,match='LOCAL_REVIEW_REQUIRED'):checked_activation(meta,raw,trusted)


@pytest.mark.parametrize('field,value',[('cpu_fallback',True),('hardware_connected',True),
    ('max_predictions',33),('expected_runtime',{'extension_sha256':'different'}),('session_id','gpu-'+'c'*32)])
def test_new_activation_cannot_change_runtime_or_scope(trusted,field,value):
    sid='gpu-'+'b'*32;files=package(sid);session=json.loads(files['session_public.json']);session[field]=value
    files['session_public.json']=dumps(session);meta,raw,_=delivery(files,sid)
    with pytest.raises(ValueError):checked_activation(meta,raw,trusted)


@pytest.mark.parametrize('extra',['../evil.py','/evil.py','gpu_wire.py'])
def test_remote_archive_paths_and_duplicate_names_rejected(trusted,extra):
    sid='gpu-'+'b'*32;meta,raw,_=delivery(package(sid),sid,extra)
    with pytest.raises(ValueError):checked_activation(meta,raw,trusted)


def test_corrupted_archive_rejected_before_extraction(trusted):
    sid='gpu-'+'b'*32;meta,raw,_=delivery(package(sid),sid)
    with pytest.raises(ValueError):checked_activation(meta,raw+b'bad',trusted)


@pytest.mark.parametrize('change',[dict(status='ready'),dict(session_id='old'),
    dict(service_remaining_sec=299),dict(service_remaining_sec=float('nan')),
    dict(service_role='viewer')])
def test_no_second_worker_expired_activation_or_viewer_gate_reuse(change):
    status=dict(status='waiting_for_worker',session_id='gpu-fixture',service_remaining_sec=1500,
        service_role='prediction_data_only_not_robot_control')
    with pytest.raises(ValueError):remaining_lifetime(dict(status,**change),'gpu-fixture')


def test_worker_remains_bounded_by_service_lifetime():
    status=dict(status='waiting_for_worker',session_id='gpu-fixture',service_remaining_sec=1500,
        service_role='prediction_data_only_not_robot_control')
    assert remaining_lifetime(status,'gpu-fixture')==1490


def test_no_wsl_command_for_invalid_identity_or_files():
    with pytest.raises(ValueError):wsl_prepare('Ubuntu-20.04','/unused','../../bad',{})
