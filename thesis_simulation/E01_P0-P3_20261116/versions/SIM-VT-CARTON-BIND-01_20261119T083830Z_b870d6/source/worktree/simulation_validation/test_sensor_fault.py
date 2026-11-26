"""Constructed sensor-contract tests, not physical or grasp acceptance."""
from copy import deepcopy
import json

import numpy as np
import pytest

from simulation_validation.sensor_fault import SensorFault, derive_depth, validate


def config():
    return dict(schema=1, kind='uncalibrated_depth_stress', seed=20261106,
                gaussian_sigma_m=.001, dropout_fraction=.05)


def test_original_depth_immutable_invalid_pixels_stay_invalid_and_frame_rng_independent():
    depth=np.full((50,60),1800,np.uint16);depth[:3]=0
    before=depth.copy();a,receipt=derive_depth(depth,.0001,config(),17)
    derive_depth(depth,.0001,config(),100)
    b,_=derive_depth(depth,.0001,config(),17)
    c,_=derive_depth(depth,.0001,config(),18)
    assert np.array_equal(depth,before) and np.array_equal(a,b)
    assert not np.array_equal(a,c) and not a[:3].any()
    assert receipt['changed_pixels']>0 and not receipt['object_truth_used']


def test_extreme_noise_does_not_wrap_negative_or_overflow_uint16():
    cfg=dict(config(), gaussian_sigma_m=.005, dropout_fraction=0.)
    depth=np.tile(np.array([1,65535],np.uint16),(100,1))
    derived,_=derive_depth(depth,.0001,cfg,0)
    assert (derived[:,0]<1000).all()
    assert ((derived[:,1]>64000)|(derived[:,1]==0)).all()


def test_legacy_independent_pixel_configuration_remains_byte_exact():
    depth=np.full((50,60),1800,np.uint16);depth[:3]=0;cfg=config()
    rng=np.random.default_rng(np.random.SeedSequence([cfg['seed'],17]))
    noise=rng.normal(0.,cfg['gaussian_sigma_m'],depth.shape)
    dropped=rng.random(depth.shape)<cfg['dropout_fraction']
    units=np.rint((depth.astype(float)*.0001+noise)/.0001)
    expected=np.where((depth==0)|dropped|(units<=0)|(units>65535),0,units).astype(np.uint16)
    assert np.array_equal(derive_depth(depth,.0001,cfg,17)[0],expected)
    assert np.array_equal(derive_depth(depth,.0001,dict(cfg,dropout_block_size_px=1,
                         dropout_hold_frames=1),17)[0],expected)


def test_block_dropout_is_correlated_bounded_and_independent_of_delivery_order():
    cfg=dict(config(),gaussian_sigma_m=0.,dropout_fraction=.2,
             dropout_block_size_px=16,dropout_hold_frames=30)
    depth=np.full((489,653),1800,np.uint16);before=depth.copy()
    a,receipt=derive_depth(depth,.0001,cfg,0)
    derive_depth(depth,.0001,cfg,99)
    b,_=derive_depth(depth,.0001,cfg,29)
    c,_=derive_depth(depth,.0001,cfg,30)
    assert np.array_equal(a,b) and not np.array_equal(b,c)
    assert np.array_equal(depth,before) and set(np.unique(a))=={0,1800}
    mask=a==0
    assert .1<float(mask.mean())<.3
    assert np.mean(mask[:,1:]==mask[:,:-1])>.96
    assert receipt['dropout_hold_frames']==30 and not receipt['object_truth_used']


def test_block_dropout_preserves_odd_image_shape_and_existing_invalid_pixels():
    cfg=dict(config(),dropout_block_size_px=64,dropout_hold_frames=300)
    depth=np.full((3,7),1800,np.uint16);depth[1,2]=0
    result,_=derive_depth(depth,.0001,cfg,2)
    assert result.shape==depth.shape and result[1,2]==0


def test_sensor_identity_time_color_and_calibration_preserved(tmp_path):
    cfg=tmp_path/'config.json';cfg.write_text(json.dumps(config()))
    fault=SensorFault(cfg,tmp_path/'audit','mujoco-test')
    arrays={'depth_raw':np.full((30,40),2000,np.uint16),'color_bgr':np.zeros((30,40,3),np.uint8),
            'joint_positions':np.arange(6.),'T_base_camera_link':np.eye(4),'T_tool_camera_link':np.eye(4)}
    meta=dict(run_id='mujoco-test',stamp_ns=1793985482004538685,sequence=21,
              simulation_time_sec=1.234,camera=dict(depth_scale=.0001),arrays_sha256='old archive')
    original=deepcopy(meta);derived,metadata=fault.apply((arrays,meta),0)
    assert meta==original and metadata=={k:v for k,v in meta.items() if k!='arrays_sha256'}
    for key in arrays.keys()-{'depth_raw'}:assert derived[key] is arrays[key]
    with pytest.raises(ValueError):fault.apply((arrays,meta),0)
    assert fault.metrics()['frames']==1


@pytest.mark.parametrize('change',[{'seed':True},{'seed':-1},{'gaussian_sigma_m':float('nan')},
    {'dropout_fraction':.51},{'target_center':[1,2,3]},{'gaussian_sigma_m':0.,'dropout_fraction':0.},
    {'dropout_block_size_px':0},{'dropout_block_size_px':65},{'dropout_hold_frames':301},
    {'dropout_hold_frames':True},{'dropout_block_size_px':2.5}])
def test_rejects_invalid_parameters_and_private_geometry(change):
    with pytest.raises(ValueError):validate(dict(config(),**change))


@pytest.mark.parametrize('frame',[0,299,300,899])
def test_finite_window_active_prefix_matches_unchanged_continuous_transform(frame):
    cfg=dict(config(),gaussian_sigma_m=0.,dropout_fraction=.5,
             dropout_block_size_px=16,dropout_hold_frames=300)
    depth=np.arange(100*120,dtype=np.uint16).reshape(100,120)
    continuous,old_row=derive_depth(depth,.0001,cfg,frame)
    transient,row=derive_depth(depth,.0001,dict(cfg,active_until_frame=900),frame)
    assert transient.tobytes()==continuous.tobytes()
    assert row['stress_active'] is True and row['active_until_frame']==900
    assert {k:v for k,v in row.items() if k not in ('stress_active','active_until_frame')}==old_row


@pytest.mark.parametrize('frame',[900,901,4501])
def test_closed_window_preserves_every_original_depth_byte_without_hole_filling(frame):
    depth=np.tile(np.array([0,1,2300,65535],np.uint16),(7,9));before=depth.copy()
    cfg=dict(config(),active_until_frame=900)
    actual,row=derive_depth(depth,.0001,cfg,frame)
    assert actual.dtype==depth.dtype and actual.shape==depth.shape
    assert actual.tobytes()==before.tobytes()==depth.tobytes()
    assert not np.shares_memory(actual,depth)
    assert row['stress_active'] is False
    assert row['changed_pixels']==row['injected_dropout_pixels']==0
    assert row['original_depth_sha256']==row['derived_depth_sha256']


def test_window_is_capture_index_based_and_independent_of_delivery_or_prior_calls():
    depth=np.full((40,60),2000,np.uint16);cfg=dict(config(),active_until_frame=12)
    a,_=derive_depth(depth,.0001,cfg,11)
    for frame in [100,12,0,9]:derive_depth(depth,.0001,cfg,frame)
    b,_=derive_depth(depth,.0001,cfg,11)
    assert a.tobytes()==b.tobytes() and a.tobytes()!=depth.tobytes()
    assert derive_depth(depth,.0001,cfg,12)[0].tobytes()==depth.tobytes()


@pytest.mark.parametrize('value',[0,-1,True,12.,4503,None,'900'])
def test_invalid_capture_window_rejects(value):
    with pytest.raises(ValueError):validate(dict(config(),active_until_frame=value))


def test_inactive_fault_keeps_source_identity_color_and_calibration(tmp_path):
    path=tmp_path/'config.json';path.write_text(json.dumps(dict(config(),active_until_frame=1)))
    fault=SensorFault(path,tmp_path/'audit','window-test')
    depth=np.array([[0,1,65535],[3000,0,1]],np.uint16)
    arrays=dict(depth_raw=depth,color_bgr=np.zeros((2,3,3),np.uint8))
    meta=dict(run_id='window-test',stamp_ns=1234567890123456789,sequence=14,
              simulation_time_sec=.068,camera=dict(depth_scale=.0001))
    result,actual_meta=fault.apply((arrays,meta),1)
    assert result['depth_raw'].tobytes()==depth.tobytes()
    assert result['color_bgr'] is arrays['color_bgr'] and actual_meta==meta
    with pytest.raises(ValueError):fault.apply((arrays,meta),1)
