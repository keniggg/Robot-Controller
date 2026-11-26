"""Constructed display contracts; no Windows GPU or grasp acceptance."""
import hashlib
import io
import json
from pathlib import Path
import queue
import sys
import threading
from types import ModuleType,SimpleNamespace
import zipfile

import pytest

from simulation_validation.viewer_follow import extract_scene,SceneFollower,WindowReload
from simulation_validation.windows_viewer import Stream,validate_frame


def bundle(extra=None):
    files={'model.xml':b'<mujoco/>','frames.json':b'[]','assets/link.stl':b'geometry'}
    manifest=dict(run_id='constructed-r2',model_sha256='m2',files={k:hashlib.sha256(v).hexdigest() for k,v in files.items()})
    stream=io.BytesIO()
    with zipfile.ZipFile(stream,'w') as z:
        z.writestr('scene/manifest.json',json.dumps(manifest))
        for name,raw in files.items():z.writestr('scene/'+name,raw)
        z.writestr('windows_viewer.py',b'raise RuntimeError("never execute package code")')
        if extra:extra(z)
    return stream.getvalue(),manifest


def test_only_verified_scene_data_extracted(tmp_path):
    raw,manifest=bundle();root=tmp_path/'scene'
    extract_scene(raw,manifest,root)
    assert sorted(str(p.relative_to(root)) for p in root.rglob('*') if p.is_file())==[
        'assets/link.stl','frames.json','manifest.json','model.xml']
    assert not (root/'windows_viewer.py').exists()


@pytest.mark.parametrize('name',['../escape','/absolute','assets/../../escape','assets\\escape','C:/escape','script.py'])
def test_bad_declared_paths_rejected_before_commit(tmp_path,name):
    raw,manifest=bundle();manifest['files'][name]='bad'
    with pytest.raises(ValueError,match='path'):extract_scene(raw,manifest,tmp_path/'scene')
    assert not (tmp_path/'scene').exists()


def test_partial_publication_hash_change_and_duplicate_archive_rejected(tmp_path):
    raw,manifest=bundle();manifest['run_id']='changed-during-download'
    with pytest.raises(ValueError,match='publication changed'):extract_scene(raw,manifest,tmp_path/'scene')
    raw,manifest=bundle(lambda z:z.writestr('scene/model.xml',b'changed'))
    with pytest.raises(ValueError,match='duplicate'):extract_scene(raw,manifest,tmp_path/'other')
    assert not list(tmp_path.iterdir())


def test_hash_mismatch_is_not_displayed(tmp_path):
    raw,manifest=bundle()
    stream=io.BytesIO()
    with zipfile.ZipFile(stream,'w') as z:
        z.writestr('scene/manifest.json',json.dumps(manifest))
        z.writestr('scene/model.xml',b'corrupt')
    with pytest.raises(ValueError,match='hash mismatch'):extract_scene(stream.getvalue(),manifest,tmp_path/'scene')
    assert not list(tmp_path.iterdir())


def test_stream_identity_change_discards_old_frames_and_old_age():
    stream=Stream.__new__(Stream);stream.lock=threading.Lock()
    stream.frame={'run_id':'old'};stream.received=123.;stream.error=''
    manifest=dict(run_id='new',model_sha256='m',state_size=1)
    stream.replace_manifest(manifest)
    assert stream.frame is None and stream.received==0. and stream.manifest is manifest
    with pytest.raises(ValueError):
        validate_frame(dict(schema=1,run_id='old',model_sha256='m',state=[0]),manifest)


def test_disconnection_preserves_offered_model_and_current_identity():
    follower=SceneFollower.__new__(SceneFollower)
    follower.current=('old','m');follower.offered=None;follower.error='';follower.pending=queue.Queue(1)
    follower.stopped=threading.Event()
    def fetch(*args):
        follower.stopped.set();raise OSError('offline')
    follower.fetch=fetch;follower.run()
    assert follower.current==('old','m') and follower.take() is None and follower.error=='offline'


def test_reload_uses_same_native_window_and_no_new_viewer(monkeypatch):
    mj=ModuleType('mujoco');mj.__version__='3.2.3';mj.__path__=[]
    api=ModuleType('mujoco.viewer');mj.viewer=api
    native=object();calls=[];model,data=object(),object()
    def reload(sim,loader):
        calls.append(sim);return loader()
    api._reload=reload
    monkeypatch.setitem(sys.modules,'mujoco',mj);monkeypatch.setitem(sys.modules,'mujoco.viewer',api)
    job=WindowReload(SimpleNamespace(_sim=lambda:native),model,data)
    assert job.done.wait(2.) and job.error is None and calls==[native]


def test_other_mujoco_versions_cannot_silently_use_private_reload(monkeypatch):
    mj=ModuleType('mujoco');mj.__version__='unsupported';mj.__path__=[]
    api=ModuleType('mujoco.viewer');mj.viewer=api
    monkeypatch.setitem(sys.modules,'mujoco',mj);monkeypatch.setitem(sys.modules,'mujoco.viewer',api)
    with pytest.raises(ValueError,match='pinned'):
        WindowReload(SimpleNamespace(_sim=lambda:object()),object(),object())
