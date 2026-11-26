"""Exact float-depth retention through an already saved lossless render reply.

Only redundant uncompressed NPY storage is removed from new remote captures.
The original NPY bytes can be reconstructed and verified without rendering.
"""
import io
import json
from pathlib import Path

from .evidence import reference, checked_path, write_new
from .gpu_wire import sha
from .render_wire_v2 import decode_pixels, identity

KIND = 'lossless_depth_npy_from_render_response_v1'


def npy_bytes(depth):
    import numpy as np
    stream=io.BytesIO();np.save(stream,depth,allow_pickle=False)
    return stream.getvalue()


def _decoded(response_ref, consumed_ref, frame_index):
    raw=checked_path(response_ref).read_bytes();reply=json.loads(raw)
    receipt=json.loads(checked_path(consumed_ref).read_bytes())
    if (sha(raw)!=receipt['response_sha256'] or identity(reply)!=identity(receipt)
        or type(frame_index) is not int or reply['frame_index']!=frame_index
        or reply['pixels_sha256']!=receipt['pixels_sha256']):
        raise ValueError('depth record source response identity differs')
    return decode_pixels(reply)[1]


def retain(prefix, depth, render_root):
    prefix=Path(prefix);frame=int(prefix.name)
    if prefix.name!='%06d'%frame:
        raise ValueError('canonical exposure filename required')
    raw_path=prefix.with_suffix('.depth.npy');artifact=prefix.with_suffix('.depth.ref.json')
    if raw_path.exists() or artifact.exists():
        raise FileExistsError('depth exposure already recorded')
    packet=Path(render_root)/('%06d'%frame)
    response=reference(packet/'response.json');consumed=reference(packet/'consumed.json')
    restored=_decoded(response,consumed,frame)
    if (restored.dtype!=depth.dtype or restored.shape!=depth.shape or
        restored.tobytes()!=depth.tobytes()):
        raise ValueError('render response does not reproduce captured depth bytes')
    raw=npy_bytes(depth)
    value=dict(kind=KIND,frame_index=frame,original_npy_name=raw_path.name,
        original_npy_sha256=sha(raw),original_npy_bytes=len(raw),
        depth_dtype=depth.dtype.str,depth_shape=list(depth.shape),depth_sha256=sha(depth.tobytes()),
        response=response,consumed=consumed,source_timestamps_unchanged=True,
        lossless=True,source_response_retained=True)
    # Read the saved source again on recovery, so changed packets fail closed.
    if npy_bytes(restored)!=raw:raise ValueError('NPY reconstruction differs')
    write_new(artifact,value)
    return value


def reconstruct(path):
    path=Path(path);value=json.loads(path.read_bytes())
    if (value.get('kind')!=KIND or value.get('lossless') is not True
        or value.get('source_response_retained') is not True
        or value.get('source_timestamps_unchanged') is not True
        or value.get('original_npy_name')!='%06d.depth.npy'%value.get('frame_index',-1)):
        raise ValueError('unsupported depth recovery record')
    depth=_decoded(value['response'],value['consumed'],value['frame_index'])
    if (depth.dtype.str!=value['depth_dtype'] or list(depth.shape)!=value['depth_shape']
        or sha(depth.tobytes())!=value['depth_sha256']):
        raise ValueError('recovered depth array differs')
    raw=npy_bytes(depth)
    if len(raw)!=value['original_npy_bytes'] or sha(raw)!=value['original_npy_sha256']:
        raise ValueError('recovered original NPY bytes differ')
    return raw


def load_depth(path):
    import numpy as np
    path=Path(path)
    return np.load(io.BytesIO(reconstruct(path)),allow_pickle=False) if path.name.endswith('.depth.ref.json') else np.load(path,allow_pickle=False)


def reference_for_depth(path):
    path=Path(path)
    if path.exists():return reference(path)
    if not path.name.endswith('.depth.npy'):raise ValueError('canonical depth filename required')
    alternative=path.with_name(path.name[:-4]+'.ref.json')
    value=json.loads(alternative.read_bytes())
    if value.get('kind')!=KIND or value.get('original_npy_name')!=path.name:
        raise ValueError('depth recovery index names another exposure')
    return reference(alternative)
