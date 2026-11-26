"""Data-only scene following for the resident Windows display.

No downloaded Python, launcher, plugin or command is executed. A replacement
model is admitted only after every declared scene byte and state layout pass
the existing viewer loader. Disconnects preserve the current window/model.
"""
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import queue
import threading
import time
import urllib.parse
import urllib.request
import zipfile


MAX_BUNDLE = 64*1024*1024
MAX_SCENE = 128*1024*1024


def scene_key(manifest):
    return (manifest['run_id'], manifest['model_sha256'])


def extract_scene(raw, expected, root):
    """Extract only hash-declared scene data, never the ZIP's launchers."""
    if len(raw)>MAX_BUNDLE:
        raise ValueError('oversized scene bundle')
    names=['manifest.json', *expected['files']]
    for name in names:
        p=PurePosixPath(name)
        if (not name or p.is_absolute() or '\\' in name or ':' in name
                or any(part in ('', '.', '..') for part in name.split('/'))
                or (name!='manifest.json' and not
                    (name in ('model.xml','frames.json') or name.startswith('assets/')))):
            raise ValueError('unexpected scene data path')
    selected={}
    with zipfile.ZipFile(io.BytesIO(raw)) as archive:
        members=archive.infolist()
        if len({m.filename for m in members})!=len(members):
            raise ValueError('duplicate archive paths')
        size=0
        for name in names:
            info=archive.getinfo('scene/'+name)
            if (info.external_attr >> 16)&0o170000 == 0o120000:
                raise ValueError('scene symlink forbidden')
            size+=info.file_size
            if size>MAX_SCENE:raise ValueError('oversized expanded scene')
            value=archive.read(info)
            if name=='manifest.json':
                if json.loads(value)!=expected:raise ValueError('publication changed during scene download')
            elif hashlib.sha256(value).hexdigest()!=expected['files'][name]:
                raise ValueError('scene hash mismatch: '+name)
            selected[name]=value
    # Commit a new cache directory only after complete byte verification.
    root=Path(root)
    root.mkdir()
    for name,value in selected.items():
        path=root/name;path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('xb') as stream:stream.write(value)
    return root


class SceneFollower:
    def __init__(self, source, scene, manifest, loader, validator):
        url=urllib.parse.urlparse(source)
        if (url.scheme not in ('http','https') or url.username or url.password
                or url.query or url.fragment):
            raise ValueError('explicit read-only display URL required')
        self.source=source.rstrip('/');self.cache=Path(scene).parent/'follow_scene_cache'
        self.cache.mkdir(exist_ok=True)
        self.loader,self.validator=loader,validator
        self.current=scene_key(manifest);self.offered=None;self.pending=queue.Queue(maxsize=1)
        self.error='';self.stopped=threading.Event();self.sequence=0
        self.thread=threading.Thread(target=self.run,name='read-only-scene-follow',daemon=True)
        self.thread.start()

    def fetch(self,route,limit):
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(self.source+route,timeout=3.) as response:raw=response.read(limit+1)
        if len(raw)>limit:raise ValueError('oversized display response')
        return raw

    def run(self):
        while not self.stopped.is_set():
            try:
                manifest=json.loads(self.fetch('/manifest.json',2*1024*1024))
                key=scene_key(manifest)
                if key!=self.current and key!=self.offered and self.pending.empty():
                    raw=self.fetch('/viewer.zip',MAX_BUNDLE);self.sequence+=1
                    identity=hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()[:16]
                    root=self.cache/('%s_%s'%(identity,time.time_ns()))
                    extract_scene(raw,manifest,root)
                    checked,model=self.loader(root)
                    frames=json.loads((root/'frames.json').read_text(encoding='utf8'))
                    if not frames:raise ValueError('scene has no recorded initial state')
                    for frame in frames:self.validator(frame,checked)
                    self.pending.put_nowait((checked,model,frames,root));self.offered=key
                self.error=''
            except Exception as exc:
                self.error=str(exc)
            self.stopped.wait(1.)

    def take(self):
        try:return self.pending.get_nowait()
        except queue.Empty:return None

    def accepted(self,manifest):
        self.current=scene_key(manifest);self.offered=None

    def close(self):
        self.stopped.set();self.thread.join(timeout=4.)


class WindowReload:
    """Pinned MuJoCo loader reloads the existing native window, on its own thread.

    MuJoCo 3.2.3's own passive viewer uses this loader. It is a private API;
    the explicit Windows upgrade therefore requires a local render check.
    This class never launches another viewer or advances physics.
    """
    def __init__(self,viewer,model,data):
        import mujoco
        import mujoco.viewer
        if mujoco.__version__!='3.2.3':raise ValueError('resident reload requires pinned MuJoCo 3.2.3')
        simulate=viewer._sim()
        if simulate is None:raise ValueError('native viewer has closed')
        self.done=threading.Event();self.error=None
        def load():
            try:
                result=mujoco.viewer._reload(simulate,lambda:(model,data))
                if result is None:raise RuntimeError('native viewer rejected scene reload')
            except Exception as exc:self.error=str(exc)
            finally:self.done.set()
        self.thread=threading.Thread(target=load,name='native-window-scene-reload',daemon=True)
        self.thread.start()
