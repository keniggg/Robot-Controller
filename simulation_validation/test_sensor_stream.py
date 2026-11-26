"""Constructed sensor-contract tests; these are not physics or grasp trials."""
import json

import numpy as np
import pytest

from .evidence import reference
from .sensor_stream import SensorStream, load_stream


def packet(seconds, run_id='mujoco-test', stamp=None):
    arrays=dict(color_bgr=np.zeros((2,3,3),np.uint8),depth_raw=np.ones((2,3),np.uint16),
                joint_positions=np.zeros(6),T_base_camera_link=np.eye(4),T_tool_camera_link=np.eye(4))
    metadata=dict(schema=1,run_id=run_id,sequence=int(seconds*25),stamp_ns=stamp or 1000000000+round(seconds*1e9),
                  simulation_time_sec=seconds,frame_id='camera_link',
                  camera=dict(width=3,height=2,fx=3.,fy=3.,cx=1.,cy=1.,depth_scale=.0001),
                  joint_names=['Joint%d'%i for i in range(1,7)],
                  time_source='actual_mujoco_time_with_declared_session_epoch')
    return arrays,metadata


def test_byte_bound_sensor_frames_preserve_clock_and_do_not_mutate_live_packet(tmp_path):
    stream=SensorStream(tmp_path/'stream','mujoco-test')
    first=packet(0.)
    stream.append(first,simulation_time=0.,cycle=0,frame_index=0)
    stream.append(packet(1.),simulation_time=1.,cycle=0,frame_index=1)
    rows=list(load_stream(stream.directory))
    assert [m['stamp_ns'] for _,m,_ in rows]==[1000000000,2000000000]
    assert 'arrays_sha256' not in first[1]
    assert np.array_equal(rows[0][2]['depth_raw'],first[0]['depth_raw'])
    assert stream.metrics()['frames']==2


@pytest.mark.parametrize('change',['clock','run','sequence','private_array','digest'])
def test_stream_rejects_cross_run_stale_clock_truth_and_tampering(tmp_path,change):
    stream=SensorStream(tmp_path/'stream','mujoco-test')
    stream.append(packet(1.),simulation_time=1.,cycle=0,frame_index=0)
    second=packet(2.)
    if change=='clock':second[1]['stamp_ns']+=10000
    if change=='run':second[1]['run_id']='other'
    if change=='sequence':second[1]['sequence']=0
    if change=='private_array':second[0]['object_pose']=np.eye(4)
    if change in ('run','private_array'):
        with pytest.raises(ValueError):stream.append(second,simulation_time=2.,cycle=0,frame_index=1)
        return
    stream.append(second,simulation_time=2.,cycle=0,frame_index=1)
    if change=='digest':
        (stream.directory/'frame_000001/sensor.npz').write_bytes(b'changed')
    with pytest.raises(ValueError):list(load_stream(stream.directory))


def test_unqualified_optical_frame_is_preserved_and_blocks_replay(tmp_path):
    stream=SensorStream(tmp_path/'stream','mujoco-test')
    stream.append(None,simulation_time=0.,cycle=0,frame_index=0)
    assert stream.metrics()['rejected_frames']==1
    with pytest.raises(ValueError,match='optical rejection'):list(load_stream(stream.directory))


def test_index_cannot_point_to_another_directory_even_with_valid_hash(tmp_path):
    stream=SensorStream(tmp_path/'stream','mujoco-test')
    stream.append(packet(0.),simulation_time=0.,cycle=0,frame_index=0)
    path=stream.directory/'frames.jsonl';row=json.loads(path.read_text())
    other=tmp_path/'outside.json';other.write_bytes((stream.directory/'frame_000000/sensor.json').read_bytes())
    row['packet']=reference(other);path.write_text(json.dumps(row)+'\n')
    with pytest.raises(ValueError,match='packet path'):list(load_stream(stream.directory))
