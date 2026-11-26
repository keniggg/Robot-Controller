"""Only checked inert renderer files may be exposed for local review."""
import json
import zipfile

import pytest

from .gpu_wire import sha
from .render_kit_delivery import artifacts


def kit(root):
    with zipfile.ZipFile(root/'render-kit.zip','x') as z:
        z.writestr('render_wire.py',b'unit source')
    raw=(root/'render-kit.zip').read_bytes()
    desc=dict(schema=1,kind='explicit_local_windows_rgbd_renderer_review',auto_execute=False,
        bundle_name='render-kit.zip',bundle_bytes=len(raw),bundle_sha256=sha(raw),
        files={'render_wire.py':sha(b'unit source')})
    (root/'render-kit.json').write_text(json.dumps(desc));return desc


def test_exact_inert_files_and_descriptor(tmp_path):
    desc=kit(tmp_path);raw,archive,actual=artifacts(tmp_path)
    assert actual==desc and sha(archive)==desc['bundle_sha256'] and json.loads(raw)==desc


@pytest.mark.parametrize('fault',['hash','size','execution','source_hash','unlisted_source'])
def test_changed_or_executable_delivery_rejected(tmp_path,fault):
    desc=kit(tmp_path)
    if fault=='hash':desc['bundle_sha256']='0'*64
    elif fault=='size':desc['bundle_bytes']+=1
    elif fault=='execution':desc['auto_execute']=True
    elif fault=='source_hash':desc['files']['render_wire.py']='0'*64
    else:desc['files']={}
    (tmp_path/'render-kit.json').write_text(json.dumps(desc))
    with pytest.raises(ValueError):artifacts(tmp_path)
