"""Constructed adapter-contract tests, not physical or grasp acceptance."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from alicia_grasp_modes.tabletop import Candidate
from simulation_validation.current_rgb_crop import refine, install


def candidate(**metrics):
    return Candidate(np.ones((8,8),np.uint8),np.array([4.,4.]),(0,0,8,8),
        np.array([.2,0.,0.]),np.array([0.,0.,.02]),np.ones(3)*.02,.2,1.,
        dict(support_current_audit_available=True,support_source='current_ring_fit',
             support_plane_base=[0.,0.,1.,0.],median_height_m=.02,**metrics),
        np.array([[0.,0.,0.],[.02,0.,0.],[.02,.02,0.],[0.,.02,0.]]))


def args(c):
    return (None,None,None,None,c,None)


def test_success_and_nonboundary_rejection_are_not_retried():
    c=candidate();calls=[]
    def success(*a,**kw):calls.append(kw);return c
    assert refine(success,*args(c)) is c and calls==[{}]
    error=ValueError('rgb_instance_shifted_from_measured_target')
    def failure(*a,**kw):calls.append(kw);raise error
    with pytest.raises(ValueError) as caught:refine(failure,*args(c))
    assert caught.value is error and calls==[{},{}]


@pytest.mark.parametrize('context',[
    {'observation_arrival_retry':True},
    {'observation_spatial_reference':{'existing':'source-owned'}},
    {'contact_spatial_reference':{'existing':'source-owned'}},
])
def test_existing_context_keeps_original_arguments_and_rejection(context):
    calls=[];c=candidate()
    def original(*a,**kw):calls.append(kw);raise ValueError('rgb_instance_reaches_search_boundary')
    with pytest.raises(ValueError,match='rgb_instance_reaches_search_boundary'):
        refine(original,*args(c),**context)
    assert calls==[context]


@pytest.mark.parametrize('field,value',[
    ('support_current_audit_available',False),('support_current_audit_available',1),
    ('support_source','historical_reference'),('support_source',None)])
def test_no_current_support_means_no_alternate_proposal(field,value):
    c=candidate();c=replace(c,metrics=dict(c.metrics,**{field:value}));calls=[]
    def original(*a,**kw):calls.append(kw);raise ValueError('rgb_instance_reaches_search_boundary')
    with pytest.raises(ValueError,match='rgb_instance_reaches_search_boundary'):
        refine(original,*args(c))
    assert calls==[{}]


def test_proposal_uses_exact_current_geometry_and_does_not_create_authority():
    c=candidate();calls=[]
    def original(*a,**kw):
        calls.append(kw)
        if len(calls)==1:raise ValueError('rgb_instance_reaches_search_boundary')
        return c
    result=refine(original,*args(c))
    reference=calls[1]['contact_spatial_reference']
    assert np.array_equal(reference['footprint_base'],c.support_footprint_base)
    assert np.array_equal(reference['support_plane_base'],c.metrics['support_plane_base'])
    assert reference['height_m']==c.metrics['median_height_m']
    assert not reference['footprint_base'].flags.writeable
    assert calls[0]=={} and set(calls[1])=={'contact_spatial_reference'}
    audit=result.metrics['simulation_rgb_crop']
    assert not any(audit[k] for k in ('contact_phase_context_created','arrival_retry_enabled',
                                    'world_truth_used','motion_authorized'))
    assert result.mask is c.mask and 'simulation_rgb_crop' not in c.metrics


def test_invalid_current_geometry_and_second_original_rejection_propagate():
    c=candidate();c=replace(c,metrics=dict(c.metrics,median_height_m=float('nan')))
    def reject(*a,**kw):raise ValueError('rgb_instance_reaches_search_boundary')
    with pytest.raises(ValueError,match='invalid_observation_spatial_reference'):
        refine(reject,*args(c))
    calls=[]
    def bounded(*a,**kw):
        calls.append(kw)
        raise ValueError('rgb_required_spatial_region_unobserved' if kw else 'rgb_instance_reaches_search_boundary')
    with pytest.raises(ValueError,match='rgb_required_spatial_region_unobserved'):
        refine(bounded,*args(candidate()))
    assert len(calls)==2


@pytest.mark.parametrize('audited',[False,True])
def test_locked_plane_requires_original_current_frame_audit(audited):
    c=candidate();c=replace(c,metrics=dict(c.metrics,support_source='locked_base_plane',
                                          support_current_audit_available=audited))
    calls=[]
    def original(*a,**kw):
        calls.append(kw)
        if len(calls)==1:raise ValueError('rgb_instance_reaches_search_boundary')
        return c
    if audited:
        result=refine(original,*args(c))
        assert result.metrics['simulation_rgb_crop']['support_plane_source']=='locked_base_plane'
        assert len(calls)==2
    else:
        with pytest.raises(ValueError,match='rgb_instance_reaches_search_boundary'):
            refine(original,*args(c))
        assert calls==[{}]


def test_install_is_explicit_reversible_and_accepts_keyword_candidate(tmp_path):
    c=candidate()
    def original(**kw):return kw['candidate']
    module=SimpleNamespace(refine_candidate=original)
    restore=install(module,tmp_path/'variant')
    try:
        assert module.refine_candidate(candidate=c) is c
        assert module.refine_candidate._simulation_rgb_search_policy=='same_frame_measured_prism'
    finally:restore()
    assert module.refine_candidate is original
