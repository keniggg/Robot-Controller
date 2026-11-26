"""Immutable display generations and a single atomically replaced pointer."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import threading
import zipfile

from .evidence import reference, write_new


def atomic_replace_json(path, value):
    path=Path(path);temporary=path.with_name(path.name+'.next')
    raw=(json.dumps(value,sort_keys=True,allow_nan=False)+'\n').encode()
    with temporary.open('xb') as stream:
        stream.write(raw);stream.flush();os.fsync(stream.fileno())
    os.replace(temporary,path)
    fd=os.open(str(path.parent),os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)


def confined(path, root):
    path=Path(path)
    if not path.is_absolute() or path.resolve()!=path or root not in path.parents:
        raise ValueError('publication path must be canonical and inside its verified root')
    return path


def validate_state(state, manifest):
    if (state.get('schema')!=1 or state.get('run_id')!=manifest['run_id']
            or state.get('model_sha256')!=manifest['model_sha256']
            or type(state.get('sequence')) is not int or state['sequence']<0
            or len(state.get('state',[]))!=manifest['state_size']
            or any(type(x) not in (int,float) or not math.isfinite(x) for x in state['state'])):
        raise ValueError('display state identity or values differ from manifest')
    static = manifest.get('capture_kind') == 'static_model_inspection'
    if static or state.get('mode') == 'static_model_inspection':
        if (not static or state.get('mode') != 'static_model_inspection'
                or state.get('real_mj_step_calls') != 0 or state.get('simulation_time_sec') != 0.
                or state.get('sequence') != 0 or state.get('cycle') != 0):
            raise ValueError('static inspection cannot claim physical progression')
    return state


def load_generation(descriptor, root):
    if descriptor.get('schema')!=1 or descriptor.get('kind')!='simulation_display_publication':
        raise ValueError('unexpected publication descriptor')
    def checked(ref):
        path=confined(ref['path'],root);raw=path.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=ref['sha256']:raise ValueError('publication hash mismatch')
        return raw
    manifest_raw=checked(descriptor['manifest']);manifest=json.loads(manifest_raw)
    archive=checked(descriptor['bundle']);state_path=confined(descriptor['state_path'],root)
    if manifest.get('schema')!=1 or manifest['mujoco_version']!='3.2.3' or manifest['run_id']!=descriptor['run_id']:
        raise ValueError('manifest protocol, version or identity mismatch')
    with zipfile.ZipFile(io.BytesIO(archive)) as zipped:
        if zipped.testzip() is not None:raise ValueError('archive CRC mismatch')
        if zipped.read('scene/manifest.json')!=manifest_raw:raise ValueError('ZIP and HTTP manifests differ')
        for name,digest in manifest['files'].items():
            if hashlib.sha256(zipped.read('scene/'+name)).hexdigest()!=digest:raise ValueError('scene asset mismatch')
        if manifest['files']['model.xml']!=manifest['model_sha256']:raise ValueError('model identity mismatch')
        frames=json.loads(zipped.read('scene/frames.json'))
        if not frames:raise ValueError('real recorded display frames required')
        for frame in frames:validate_state(frame,manifest)
    validate_state(json.loads(state_path.read_bytes()),manifest)
    return dict(descriptor=descriptor,manifest=manifest,manifest_raw=manifest_raw,
        archive=archive,state_path=state_path)


def publish(pointer, capture, package, root):
    pointer=confined(pointer,root);capture=confined(capture,root);package=confined(package,root)
    manifest=json.loads((capture/'scene/manifest.json').read_text())
    descriptor=dict(schema=1,kind='simulation_display_publication',run_id=manifest['run_id'],
        manifest=reference(capture/'scene/manifest.json'),bundle=reference(package/'viewer.zip'),
        state_path=str(capture/'latest.json'))
    load_generation(descriptor,root)
    descriptor_path=package/'publication.json';write_new(descriptor_path,descriptor)
    for path in [package/'viewer.zip',descriptor_path,capture/'scene/manifest.json',
            *[capture/'scene'/name for name in manifest['files']]]:
        with path.open('rb') as stream:os.fsync(stream.fileno())
    if pointer.exists():
        previous=json.loads(pointer.read_text())
        if previous.get('kind')!='simulation_display_publication':raise ValueError('refusing to overwrite unrelated pointer')
    atomic_replace_json(pointer,descriptor)
    return descriptor


class PublicationReader:
    def __init__(self,pointer,root):
        self.pointer=confined(pointer,root);self.root=root
        self.raw=None;self.current=None;self.lock=threading.Lock()

    def get(self):
        with self.lock:
            raw=self.pointer.read_bytes()
            if raw!=self.raw:
                candidate=load_generation(json.loads(raw),self.root)
                self.current=candidate;self.raw=raw
            return self.current


def read_state(generation):
    raw=generation['state_path'].read_bytes()
    return raw,validate_state(json.loads(raw),generation['manifest'])
