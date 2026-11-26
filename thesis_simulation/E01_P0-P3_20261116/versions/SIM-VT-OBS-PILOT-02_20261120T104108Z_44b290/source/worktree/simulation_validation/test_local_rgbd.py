"""Display contracts only; these are not physical grasp experiments."""
import ast
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import zipfile

import numpy as np
import pytest

from simulation_validation.local_rgbd import colour_depth, camera_for_panel, TURBO_RGB
from simulation_validation.viewer_upgrade import FILES,load_upgrade


def test_fixed_depth_colours_match_existing_ubuntu_palette_and_invalid_pixels():
    import cv2
    reference=cv2.applyColorMap(np.arange(256,dtype=np.uint8).reshape(256,1),cv2.COLORMAP_TURBO)[:,0,::-1]
    assert np.array_equal(TURBO_RGB,reference)
    depth=np.array([[.1,1.5,float('nan'),float('inf'),0.,2.,-.1]],dtype=np.float32)
    image,valid=colour_depth(depth)
    assert valid.tolist()==[[True,True,False,False,False,False,False]]
    assert np.array_equal(image[0,0],TURBO_RGB[0]) and np.array_equal(image[0,1],TURBO_RGB[-1])
    assert not image[0,2:].any()


@pytest.mark.parametrize('field,value',[('run_id','wrong'),('model_sha256','wrong'),('cycle',2),
    ('sequence',11),('simulation_time_sec',1.1)])
def test_camera_from_other_session_cycle_or_future_is_rejected(field,value):
    frame=dict(run_id='r',model_sha256='m',cycle=0,sequence=10,simulation_time_sec=1.)
    camera=deepcopy(frame);camera[field]=value
    with pytest.raises(ValueError):camera_for_panel(camera,frame)


def test_display_keeps_source_identity_and_does_not_mutate_telemetry():
    frame=dict(run_id='r',model_sha256='m',cycle=0,sequence=10,simulation_time_sec=1.)
    camera=dict(frame,sequence=9,simulation_time_sec=.9);before=deepcopy(frame)
    assert camera_for_panel(camera,frame) is camera and frame==before


def test_local_renderer_has_no_step_control_or_network_calls():
    path=Path(__file__).with_name('local_rgbd.py');tree=ast.parse(path.read_text())
    names={n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute)}
    assert not names.intersection({'mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta',
                                   'urlopen','request','socket','connect','send','sendall'})


def upgrade(tmp_path,extra=False):
    bundle=tmp_path/'viewer-upgrade.zip';files={name:b'# explicit reviewed viewer\n' for name in FILES}
    with zipfile.ZipFile(bundle,'x') as z:
        for name,content in files.items():z.writestr(name,content)
        if extra:z.writestr('../escape.py','bad')
    info=dict(schema=1,kind='explicit_local_viewer_upgrade',auto_execute=False,bundle_name=bundle.name,
        bundle_sha256=hashlib.sha256(bundle.read_bytes()).hexdigest(),
        files={name:hashlib.sha256(content).hexdigest() for name,content in files.items()})
    path=tmp_path/'viewer-upgrade.json';path.write_text(json.dumps(info));return path,bundle


def test_upgrade_is_separate_hash_bound_source_only_bundle(tmp_path):
    path,bundle=upgrade(tmp_path);raw,data,info=load_upgrade(path,tmp_path)
    assert data==bundle.read_bytes() and not info['auto_execute']
    bundle.write_bytes(b'changed')
    with pytest.raises(ValueError,match='digest'):load_upgrade(path,tmp_path)


def test_upgrade_path_injection_is_rejected(tmp_path):
    path,_=upgrade(tmp_path,extra=True)
    with pytest.raises(ValueError,match='unexpected paths'):load_upgrade(path,tmp_path)
