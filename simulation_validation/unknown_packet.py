"""Strict sensor-only handoff. No simulator model or object truth is admissible."""
import json
from pathlib import Path

from .evidence import reference

META_KEYS = frozenset(('schema','run_id','sequence','stamp_ns','simulation_time_sec',
    'frame_id','camera','joint_names','arrays_sha256','time_source'))
CAMERA_KEYS = frozenset(('width','height','fx','fy','cx','cy','depth_scale'))
ARRAY_KEYS = frozenset(('color_bgr','depth_raw','joint_positions','T_base_camera_link','T_tool_camera_link'))


def load_packet(directory):
    import numpy as np
    directory=Path(directory);meta=json.loads((directory/'sensor.json').read_bytes())
    if set(meta)!=META_KEYS or set(meta.get('camera',{}))!=CAMERA_KEYS:
        raise ValueError('sensor-only metadata allowlist violated; scene truth is forbidden')
    if (meta['schema']!=1 or meta['frame_id']!='camera_link'
            or type(meta['sequence']) is not int or meta['sequence']<0
            or type(meta['stamp_ns']) is not int or meta['stamp_ns']<=0
            or meta['joint_names']!=['Joint%d'%i for i in range(1,7)]):
        raise ValueError('invalid sensor identity or time')
    if reference(directory/'sensor.npz')['sha256']!=meta['arrays_sha256']:
        raise ValueError('sensor array digest differs')
    with np.load(directory/'sensor.npz',allow_pickle=False) as archive:
        if set(archive.files)!=ARRAY_KEYS:
            raise ValueError('sensor-only array allowlist violated; masks and geometry are forbidden')
        arrays={k:archive[k].copy() for k in archive.files}
    h,w=meta['camera']['height'],meta['camera']['width']
    if (arrays['color_bgr'].shape!=(h,w,3) or arrays['color_bgr'].dtype!=np.uint8
            or arrays['depth_raw'].shape!=(h,w) or arrays['depth_raw'].dtype!=np.uint16
            or arrays['joint_positions'].shape!=(6,)):
        raise ValueError('invalid sensor array dimensions or type')
    for key in ('T_base_camera_link','T_tool_camera_link'):
        t=arrays[key]
        if (t.shape!=(4,4) or not np.isfinite(t).all()
                or not np.allclose(t[3],[0,0,0,1],atol=1e-10,rtol=0)
                or not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-8,rtol=0)):
            raise ValueError('invalid camera calibration transform')
    if not np.isfinite(arrays['joint_positions']).all():raise ValueError('nonfinite virtual joint feedback')
    return meta,arrays
