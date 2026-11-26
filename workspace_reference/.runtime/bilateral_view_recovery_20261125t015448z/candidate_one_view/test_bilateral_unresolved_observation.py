"""Offline candidate tests; synthetic cameras are not robot motion proofs."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
HERE = Path(__file__).resolve().parent
for path in (ROOT/'src/alicia_grasp_modes/src',
             ROOT/'src/alicia_flexible_grasp_supervisor/src'):
    sys.path.insert(0, str(path))
import alicia_grasp_modes
alicia_grasp_modes.__path__.insert(0, str(HERE))
from alicia_grasp_modes.bilateral_unresolved_observation import (
    FIELD, POLICY, bind_unresolved_first_side_exploration,
    validate_unresolved_first_side_evidence,
)
from alicia_grasp_modes.observe_return_visual import (
    missing_side_observation_span, missing_side_view_gain,
)

AUDIT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/'
    '20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/keyframes_audits/'
    '835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json')
GEN58 = ROOT/'src/alicia_grasp_modes/tests/fixtures/gen58_observation_shared_band_gain.json'


def current():
    raw = AUDIT.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == AUDIT.stem
    audit = json.loads(raw)
    trigger = audit['observe_return']['trigger_evidence']
    gaps = deepcopy(trigger['measured_missing_sides'])
    binding = {k:trigger[k] for k in ('request_id', 'generation', 'target_epoch',
        'target_track_id', 'snapshot_stamp_ns')}
    return gaps, binding


def bind(gaps, binding, **kw):
    options = dict(depth_uncertainty_m=.003, source_binding=binding,
        session_version=2, max_observations=1, completed_observations=0)
    options.update(kw)
    return bind_unresolved_first_side_exploration(gaps, **options)


def synthetic(*, span_a=.0006, span_b=.0017, common=None, height=.022):
    gap = dict(failure_code='BILATERAL_SURFACE_EVIDENCE_MISSING', angle_deg=0.,
        side_measurement_basis='before_common_support_intersection',
        missing_side_policy='insufficient_samples_or_weakest_independent_height',
        minimum_points_per_side=12, negative_measured_points=50, positive_measured_points=60,
        negative_measured_height_m=span_a, positive_measured_height_m=span_b,
        negative_support_height_bounds_m=[.008, .008+span_a],
        positive_support_height_bounds_m=[.006, .006+span_b],
        support_height_reference='target_center_along_support_normal',
        measured_common_height_m=common, object_height_m=height, whole_obb_width_m=.03,
        target_center_base_m=[0.,0.,0.], jaw_axis_base=[1.,0.,0.],
        initial_camera_origin_base_m=[0.,0.,.2], missing_side_signs=[-1],
        target_epoch=4, target_track_id='synthetic', source_view_stamps_ns=[20,30],
        contact_or_motion_authorized=False)
    binding=dict(request_id=7, generation=1, target_epoch=4,
        target_track_id='synthetic', snapshot_stamp_ns=30)
    return gap,binding


def test_candidate_paths_are_actual_candidate_modules():
    import alicia_grasp_modes.bilateral_unresolved_observation as helper
    import alicia_grasp_modes.observe_return_visual as visual
    assert Path(helper.__file__).resolve() == HERE/'bilateral_unresolved_observation.py'
    assert Path(visual.__file__).resolve() == HERE/'observe_return_visual.py'


@pytest.mark.parametrize('index', range(3))
def test_current_gen10_record_is_capped_before_and_exploration_only_after(index):
    gaps,binding = current(); before=deepcopy(gaps)
    gap=gaps[index]; sign=gap['missing_side_signs'][0]
    center=np.asarray(gap['target_center_base_m']); jaw=np.asarray(gap['jaw_axis_base'])
    # Construct an unattested camera origin only to exercise directional math.
    initial=np.asarray(gap['initial_camera_origin_base_m'])-center
    transverse=initial-jaw*float(jaw@initial); transverse/=np.linalg.norm(transverse)
    camera=center+sign*.12*jaw+.12*transverse
    assert not missing_side_view_gain([gap],camera,.003,predicted_gain_target_m=.002)['ok']
    typed=bind([gap],binding)[0]
    assert {k:v for k,v in typed.items() if k!=FIELD} == gap
    span,evidence=missing_side_observation_span(typed,sign)
    assert span==gap['object_height_m'] and evidence['observation_span_policy']==POLICY
    gain=missing_side_view_gain([typed],camera,.003,predicted_gain_target_m=.002)
    assert gain['ok'] and gain['predicted_new_side_gain_m']>.003
    assert gain['contact_or_motion_authorized'] is False
    assert gain['common_contact_band_predicted'] is False
    assert gain['measured_registration_required'] is True
    assert gaps==before
    assert bind([typed],binding)[0]==typed


def test_original_gen58_remains_capped_and_original_selected_view_rejected():
    raw=GEN58.read_bytes()
    assert hashlib.sha256(raw).hexdigest()=='e4e68afa607469334f63c7ac8859ae970ebec8a6e739edc2b6c9291331201711'
    data=json.loads(raw)
    gap=next(g for g in data['original_gaps']
        if g['angle_deg']==data['selected_original_gain']['angle_deg'])
    span,proof=missing_side_observation_span(gap,-1)
    assert span==pytest.approx(.008696457249972032)
    assert proof['observation_span_policy']=='retained_opposite_height_span_prediction_v1'
    for name in ('planned_T_base_camera_link','actual_later_T_base_camera_link'):
        assert not missing_side_view_gain(data['original_gaps'],np.asarray(data[name])[:3,3],.003)['ok']


@pytest.mark.parametrize('span,expected',[(.003-1e-12,True),(.003,True),(.003+1e-12,False)])
@pytest.mark.parametrize('side',['negative','positive'])
def test_resolution_boundary_and_any_resolved_side_keep_original_cap(span,expected,side):
    g,b=synthetic()
    g[side+'_measured_height_m']=span
    low=g[side+'_support_height_bounds_m'][0]
    g[side+'_support_height_bounds_m']=[low,low+span]
    typed=bind([g],b)[0]
    assert (FIELD in typed) is expected
    if not expected: assert typed==g


@pytest.mark.parametrize('common',[1e-12,.001,.003,.02])
def test_positive_existing_common_band_is_never_reclassified(common):
    g,b=synthetic(common=common)
    assert bind([g],b)==(g,)


@pytest.mark.parametrize('max_views,done,expected',[(1,0,True),(1,1,False),(2,0,True),(3,0,True),
    (3,1,False),(3,2,False),(3,3,False)])
def test_initial_only_budget_requirement(max_views,done,expected):
    g,b=synthetic(); out=bind([g],b,max_observations=max_views,completed_observations=done)[0]
    assert (FIELD in out) is expected


@pytest.mark.parametrize('kw',[
    {'session_version':1},{'session_version':True},{'max_observations':4},
    {'max_observations':0},{'max_observations':True},{'completed_observations':-1},
    {'completed_observations':4},{'completed_observations':False},
    {'depth_uncertainty_m':0.},{'depth_uncertainty_m':-.003},
    {'depth_uncertainty_m':float('nan')},{'depth_uncertainty_m':float('inf')},
    {'depth_uncertainty_m':True},{'depth_uncertainty_m':'.003'},
])
def test_invalid_budget_or_resolution_is_rejected(kw):
    g,b=synthetic()
    with pytest.raises(ValueError):bind([g],b,**kw)


@pytest.mark.parametrize('fault',[
    'missing_binding','wrong_epoch','wrong_track','old_stamp','future_source',
    'duplicated_stamp','float_stamp','missing_basis','missing_bounds','wrong_bounds',
    'missing_common_result','bad_span','bad_count','authority_claim','partial_marker',
])
def test_missing_or_conflicting_evidence_never_falls_back(fault):
    g,b=synthetic()
    if fault=='missing_binding':del b['request_id']
    elif fault=='wrong_epoch':b['target_epoch']+=1
    elif fault=='wrong_track':b['target_track_id']='other'
    elif fault=='old_stamp':b['snapshot_stamp_ns']=20
    elif fault=='future_source':g['source_view_stamps_ns']=[20,31]
    elif fault=='duplicated_stamp':g['source_view_stamps_ns']=[20,30,30]
    elif fault=='float_stamp':g['source_view_stamps_ns']=[20,30.]
    elif fault=='missing_basis':del g['side_measurement_basis']
    elif fault=='missing_bounds':del g['negative_support_height_bounds_m']
    elif fault=='wrong_bounds':g['positive_support_height_bounds_m']=[0.,.02]
    elif fault=='missing_common_result':del g['measured_common_height_m']
    elif fault=='bad_span':g['negative_measured_height_m']=float('nan')
    elif fault=='bad_count':g['positive_measured_points']=True
    elif fault=='authority_claim':g['contact_or_motion_authorized']=True
    else:g[FIELD]={}
    with pytest.raises((ValueError,KeyError)):bind([g],b)


@pytest.mark.parametrize('fault',['measurement','source_binding','budget','noise','claim','checksum'])
def test_typed_proof_tampering_is_rejected(fault):
    g,b=synthetic(); typed=bind([g],b)[0]
    if fault=='measurement':typed['positive_measured_points']+=1
    elif fault=='source_binding':typed[FIELD]['source_binding']['request_id']+=1
    elif fault=='budget':typed[FIELD]['observation_budget']['max_observations']=2
    elif fault=='noise':typed[FIELD]['depth_uncertainty_m']=.01
    elif fault=='claim':typed[FIELD]['contact_or_motion_authorized']=True
    else:typed[FIELD]['evidence_sha256']='0'*64
    with pytest.raises(ValueError):validate_unresolved_first_side_evidence(typed)
    result=missing_side_view_gain([typed],[-.12,0.,.12],.003)
    assert not result['ok'] and result['code']=='OBSERVE_RETURN_VIEW_GAIN_INPUT_INVALID'


def test_rebind_to_another_current_source_or_budget_is_rejected():
    g,b=synthetic(); typed=bind([g],b)[0]
    changed=dict(b,request_id=b['request_id']+1)
    with pytest.raises(ValueError):bind([typed],changed)
    with pytest.raises(ValueError):bind([typed],b,max_observations=2)
    with pytest.raises(ValueError):bind([typed],b,depth_uncertainty_m=.004)


@pytest.mark.parametrize('camera',[[0.,0.,.12],[0.,0.,.3],[-.01,0.,.001]])
def test_radial_or_inside_side_plane_still_rejects(camera):
    g,b=synthetic(); typed=bind([g],b)[0]
    assert not missing_side_view_gain([typed],camera,.003)['ok']


@pytest.mark.parametrize('noise',[.002,.004])
def test_gain_cannot_use_resolution_different_from_bound_source(noise):
    g,b=synthetic(); typed=bind([g],b)[0]
    result=missing_side_view_gain([typed],[-.12,0.,.12],noise)
    assert not result['ok'] and result['code']=='OBSERVE_RETURN_VIEW_GAIN_INPUT_INVALID'


@pytest.mark.parametrize('scale',[.5,1.,2.])
@pytest.mark.parametrize('sign',[-1,1])
def test_prediction_scales_and_rotates_without_inventing_measurements(scale,sign):
    g,b=synthetic(); R=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    shift=np.array([.2,-.1,.3])
    for key in ('target_center_base_m','initial_camera_origin_base_m'):
        g[key]=(shift+scale*(R@np.asarray(g[key]))).tolist()
    g['jaw_axis_base']=(R@np.asarray(g['jaw_axis_base'])).tolist()
    g['missing_side_signs']=[sign]
    for key in ('object_height_m','whole_obb_width_m','negative_measured_height_m','positive_measured_height_m'):
        g[key]*=scale
    for side in ('negative','positive'):
        g[side+'_support_height_bounds_m']=[x*scale for x in g[side+'_support_height_bounds_m']]
    typed=bind([g],b,depth_uncertainty_m=.003*scale)[0]
    camera=shift+scale*(R@np.asarray([sign*.12,0.,.12]))
    result=missing_side_view_gain([typed],camera,.003*scale)
    assert result['ok'] and result['predicted_new_side_gain_m']>.003*scale
    assert {k:v for k,v in typed.items() if k!=FIELD}==g


@pytest.mark.parametrize('fault',['few_points','zero_span','object_too_short'])
def test_existing_unpaired_and_unresolvable_object_paths_unchanged(fault):
    g,b=synthetic()
    if fault=='few_points':g['positive_measured_points']=11
    elif fault=='zero_span':
        g['positive_measured_height_m']=0.
        g['positive_support_height_bounds_m']=[.006,.006]
    else:g['object_height_m']=.002
    assert bind([g],b)==(g,)
