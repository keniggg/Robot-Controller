import hashlib
import numpy as np
import pytest
from degradation import EmpiricalTemplate, apply_spatial, TemporalDegrader


def inputs(shape=(9, 13)):
    return np.full((*shape, 3), 74, np.uint8), np.full(shape, .2, np.float32)


def template(shape=(9, 13)):
    support = np.ones(shape, bool); support[:2] = False
    loss = np.zeros(shape, bool); loss[4:6, 3:6] = True
    return EmpiricalTemplate(loss, support, 'camera-a', 'same-scene-A', '/historical/depth.npy', 'a'*64)


def test_ideal_preserves_original_arrays_and_owns_outputs():
    rgb, depth = inputs();depth[3,4]=0
    out = apply_spatial(rgb, depth, {'mode':'ideal'}, 0)
    np.testing.assert_array_equal(out['rgb'], rgb);np.testing.assert_array_equal(out['depth_m'], depth)
    out['depth_m'][2,2]=8;assert depth[2,2] == np.float32(.2)
    assert out['missing_mask'].sum()==1


def test_empirical_replay_separates_structural_padding_from_missingness():
    rgb,depth=inputs();t=template()
    out=apply_spatial(rgb,depth,{'mode':'empirical_mask_replay'},5,empirical_template=t,camera_signature='camera-a',condition_id='same-scene-A')
    assert out['provenance']['structural_unsupported_pixels']==26
    assert out['provenance']['missing_within_support_pixels']==6
    assert not out['missing_mask'][:2].any()
    np.testing.assert_array_equal(out['depth_m'][t.support_mask&~t.loss_mask], depth[t.support_mask&~t.loss_mask])
    assert out['provenance']['source']['kind']=='measured_condition_local'
    assert np.all(depth==.2)


@pytest.mark.parametrize('camera,condition',[('wrong','same-scene-A'),('camera-a','other-scene')])
def test_replay_rejects_camera_and_condition_extrapolation(camera,condition):
    rgb,depth=inputs()
    with pytest.raises(ValueError,match='mismatch'):
        apply_spatial(rgb,depth,{'mode':'empirical_mask_replay'},0,empirical_template=template(),camera_signature=camera,condition_id=condition)


def test_replay_rejects_resizing_template():
    rgb,depth=inputs((7,8))
    with pytest.raises(ValueError,match='raster_mismatch'):
        apply_spatial(rgb,depth,{'mode':'empirical_mask_replay'},0,empirical_template=template(),camera_signature='camera-a',condition_id='same-scene-A')


@pytest.mark.parametrize('mode',['ideal','empirical_mask_replay'])
def test_hypothetical_noise_cannot_be_mislabeled_measured(mode):
    rgb,depth=inputs()
    with pytest.raises(ValueError,match='hypothesis_parameters'):
        apply_spatial(rgb,depth,{'mode':mode,'depth_noise_sigma_m':.001},0)


def test_sensitivity_seed_and_block_structure_and_no_original_mutation():
    rgb,depth=inputs((12,16));a=depth.copy();config={'mode':'parameter_sensitivity','seed':17,'dropout_probability':.5,'block_size_px':4}
    x=apply_spatial(rgb,depth,config,2);y=apply_spatial(rgb,depth,config,2)
    np.testing.assert_array_equal(x['depth_m'],y['depth_m']);np.testing.assert_array_equal(depth,a)
    for row in range(0,12,4):
        for col in range(0,16,4):assert np.unique(x['depth_m'][row:row+4,col:col+4]).size==1
    assert x['provenance']['source']['kind']=='assumed_parameter_sensitivity'


@pytest.mark.parametrize('key,value',[('depth_noise_sigma_m',float('nan')),('dropout_probability',1.2),('seed',True),('block_size_px',0)])
def test_invalid_parameters_refuse(key,value):
    rgb,depth=inputs()
    with pytest.raises(ValueError):apply_spatial(rgb,depth,{'mode':'parameter_sensitivity',key:value},0)


def test_depth_unit_and_nonfinite_refuse():
    rgb,depth=inputs()
    with pytest.raises(ValueError):apply_spatial(rgb,(depth*1000).astype(np.uint16),{'mode':'ideal'},0)
    depth[0,0]=np.nan
    with pytest.raises(ValueError):apply_spatial(rgb,depth,{'mode':'ideal'},0)


def test_edge_dropout_uses_observed_depth_edges_without_gt():
    rgb,depth=inputs((8,12));depth[:,6:]=.4
    x=apply_spatial(rgb,depth,{'mode':'parameter_sensitivity','edge_dropout_probability':1.,'edge_threshold_m':.05},0)
    assert np.all(x['depth_m'][:,5:7]==0.)
    assert np.all(x['depth_m'][:,:5]>.0)
    assert not x['provenance']['uses_hidden_ground_truth']


def test_temporal_drop_has_no_fabricated_measurement_or_age():
    rgb,depth=inputs();x=TemporalDegrader({'drop_probability':1.}).process(0,0.,rgb,depth)
    assert not x['present'] and x['rgb'] is None and x['source_frame_id'] is None and x['frame_age'] is None
    assert x['delivery_sim']==0.


def test_temporal_repeat_carries_original_acquisition_and_age():
    rgb,depth=inputs();m=TemporalDegrader({'repeat_probability':1.,'delay_s':.15})
    a=m.process(0,0.,rgb,depth);rgb[:]=99;b=m.process(1,.1,rgb,depth)
    assert b['source_frame_id']==0 and b['acquisition_sim']==0.
    assert b['delivery_sim']==.25 and b['frame_age']==.25 and b['repeated']
    assert b['rgb'][0,0,0]==74


def test_temporal_async_depth_uses_past_only_and_records_both_clocks():
    rgb,depth=inputs();m=TemporalDegrader({'depth_lag_frames':1,'delay_s':.02})
    a=m.process(0,0.,rgb,depth);b=m.process(1,.1,rgb,depth)
    assert a['present'] and not a['depth_present'] and a['depth_m'] is None
    assert b['source_frame_id']==1 and b['depth_source_frame_id']==0
    assert b['acquisition_sim']==.1 and b['depth_acquisition_sim']==0.
    assert b['frame_age']==pytest.approx(.02) and b['depth_frame_age']==pytest.approx(.12)


def test_temporal_seed_reproducibility_order_and_original_arrays():
    rgb,depth=inputs();cfg={'seed':17,'drop_probability':.3,'repeat_probability':.4,'delay_s':.1,'delay_jitter_s':.05}
    def run():
        m=TemporalDegrader(cfg);return [{k:v for k,v in m.process(i,i*.1,rgb,depth).items() if k not in ['rgb','depth_m']} for i in range(10)]
    assert run()==run();assert np.all(rgb==74) and np.all(depth==.2)
    m=TemporalDegrader({});m.process(1,.1,rgb,depth)
    with pytest.raises(ValueError,match='increasing'):m.process(1,.2,rgb,depth)


def test_temporal_history_bounded_and_output_is_independent_copy():
    rgb,depth=inputs((7,11));rhash=hashlib.sha256(rgb.tobytes()).hexdigest();dhash=hashlib.sha256(depth.tobytes()).hexdigest();m=TemporalDegrader({'depth_lag_frames':2,'repeat_probability':.5})
    for i in range(200):
        out=m.process(i,i*.1,rgb,depth)
        assert len(m.history)<=3
        if out['rgb'] is not None:out['rgb'][:]=0
        if out['depth_m'] is not None:out['depth_m'][:]=0
    assert hashlib.sha256(rgb.tobytes()).hexdigest()==rhash
    assert hashlib.sha256(depth.tobytes()).hexdigest()==dhash
    assert np.all(m.history[-1]['rgb']==74) and np.all(m.history[-1]['depth_m']==.2)


def test_temporal_camera_change_rejected_before_recording_new_frame():
    rgb,depth=inputs();m=TemporalDegrader({});m.process(0,0.,rgb,depth)
    with pytest.raises(ValueError,match='raster_changed'):m.process(1,.1,*inputs((5,8)))
    assert m.last_frame_id==0 and len(m.history)==1


def test_real_history_template_hash_support_and_scope():
    from pathlib import Path
    import json
    from degradation import load_empirical_template
    p=Path(__file__).parent/'history_masks/mask_bank_index.json'
    if not p.exists():p=Path(__file__).resolve().parents[2]/'camera_history/quality_analysis/history_masks/mask_bank_index.json'
    if not p.exists():pytest.skip('optional measured-history bank not beside test; synthetic contract tests remain available')
    ix=json.loads(p.read_text());entry=ix['templates'][0];t=load_empirical_template(p,entry['condition_id'],entry['frame_id'])
    assert t.support_mask.sum()==307200 and (~t.support_mask).sum()==12117
    assert not (t.loss_mask&~t.support_mask).any()
    rgb,depth=inputs(t.loss_mask.shape)
    out=apply_spatial(rgb,depth,{'mode':'empirical_mask_replay'},0,empirical_template=t,camera_signature=t.camera_signature,condition_id=t.condition_id)
    assert out['provenance']['missing_within_support_pixels']==entry['loss_within_support_count']
