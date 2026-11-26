"""Mock packet contract tests, explicitly not physics/perception acceptance."""
import json
import numpy as np
import pytest

from simulation_validation.evidence import reference
from simulation_validation.unknown_packet import load_packet


def packet(path,extra_array=None,extra_meta=None):
    arrays=dict(color_bgr=np.zeros((2,3,3),np.uint8),depth_raw=np.ones((2,3),np.uint16),
        joint_positions=np.zeros(6),T_base_camera_link=np.eye(4),T_tool_camera_link=np.eye(4))
    if extra_array:arrays.update(extra_array)
    np.savez_compressed(path/'sensor.npz',**arrays)
    meta=dict(schema=1,run_id='mujoco-test',sequence=0,stamp_ns=1000000000,simulation_time_sec=0.,
        frame_id='camera_link',camera=dict(width=3,height=2,fx=2.,fy=2.,cx=1.,cy=1.,depth_scale=.001),
        joint_names=['Joint%d'%i for i in range(1,7)],arrays_sha256=reference(path/'sensor.npz')['sha256'],
        time_source='mock_contract_test')
    if extra_meta:meta.update(extra_meta)
    (path/'sensor.json').write_text(json.dumps(meta))


def test_sensor_only_packet_roundtrip(tmp_path):
    packet(tmp_path);meta,arrays=load_packet(tmp_path)
    assert meta['sequence']==0
    assert arrays['depth_raw'].dtype==np.uint16


@pytest.mark.parametrize('key',['object_size','object_pose','object_mask','geom_id','grasp_pose','hidden_surface'])
def test_world_truth_arrays_are_rejected(tmp_path,key):
    packet(tmp_path,extra_array={key:np.ones(3)})
    with pytest.raises(ValueError,match='allowlist'):load_packet(tmp_path)


@pytest.mark.parametrize('key',['scene','world_model','target_size_m','target_pose','sampling_seed','graspable_side_limit'])
def test_world_truth_metadata_is_rejected(tmp_path,key):
    packet(tmp_path,extra_meta={key:'forbidden'})
    with pytest.raises(ValueError,match='allowlist'):load_packet(tmp_path)


def test_modified_pixels_fail_hash_binding(tmp_path):
    packet(tmp_path)
    with (tmp_path/'sensor.npz').open('ab') as stream:stream.write(b'changed')
    with pytest.raises(ValueError,match='digest'):load_packet(tmp_path)
