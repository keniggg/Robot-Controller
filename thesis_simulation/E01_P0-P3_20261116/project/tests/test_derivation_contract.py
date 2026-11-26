"""Pure in-memory tests; no simulated/hardware acquisition or data output."""
from copy import deepcopy
import json
from pathlib import Path
import numpy as np
import pytest
from derive_saved_pilot import check_config,metrics,bound

CONFIG=Path(__file__).parent/'degradation_pilot.json'
if not CONFIG.exists():CONFIG=Path(__file__).resolve().parents[2]/'project/configs/degradation_pilot.json'


def cfg():return json.loads(CONFIG.read_text())


def test_default_config_bounded_ideal_and_labeled_hypothesis_only():
    c=cfg();check_config(c)
    assert c['max_trials']==3 and c['max_frames_per_trial']==12
    assert not c['empirical_mask_replay']['enabled']
    hypothetical=[x for x in c['spatial_conditions'] if x['parameters']['mode']=='parameter_sensitivity']
    assert len(hypothetical)<=3 and all('hypothesis' in x['parameter_source'] for x in hypothetical)
    assert all('seed' in x['parameters'] for x in c['spatial_conditions'])
    assert c['applies_to_phases']=='all_selected_recorded_phases'


def test_real_condition_masks_cannot_silently_apply_to_synthetic_pilot():
    c=cfg();c['spatial_conditions'][1]['parameters']['mode']='empirical_mask_replay'
    with pytest.raises(ValueError,match='empirical_replay_disallowed'):check_config(c)
    c=cfg();c['empirical_mask_replay']['enabled']=True
    with pytest.raises(ValueError,match='empirical_templates_not_authorized'):check_config(c)


def test_condition_limit_and_no_overwriting_same_condition():
    c=cfg();c['spatial_conditions'].append(deepcopy(c['spatial_conditions'][1]))
    with pytest.raises(ValueError,match='duplicate_condition'):check_config(c)
    c=cfg();c['max_trials']=4
    with pytest.raises(ValueError,match='budget'):check_config(c)


def test_observation_quality_denominator_and_ideal_comparison_are_explicit():
    original=np.full((3,4),.2,np.float32);depth=original.copy();depth[0,0]=0.;support=np.ones((3,4),bool);support[-1]=False
    m=metrics(depth,original,support,[.03,2.])
    assert m['support_pixels']==8 and m['valid_depth_pixels_in_operating_range']==7
    assert m['valid_depth_ratio_in_support']==pytest.approx(7/8)
    assert m['zero_ratio_in_support']==pytest.approx(1/8)
    assert m['mean_abs_difference_to_saved_ideal_m']==0.
    assert m['difference_reference']=='saved_ideal_MuJoCo_depth_not_real_camera_error'
    np.testing.assert_array_equal(original,np.full((3,4),.2,np.float32))


def test_path_resolution_stays_inside_independent_root():
    r=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116').resolve()
    assert bound(r,'datasets/raw/foo.npy')==r/'datasets/raw/foo.npy'
    with pytest.raises(ValueError,match='outside'):bound(r,'../../outside.npy')
