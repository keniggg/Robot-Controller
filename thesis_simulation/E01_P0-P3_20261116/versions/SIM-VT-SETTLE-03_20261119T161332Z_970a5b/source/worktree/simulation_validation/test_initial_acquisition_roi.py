"""Constructed search-domain tests; measured-frame replay is separately logged."""
from dataclasses import asdict

import numpy as np
import pytest
from alicia_grasp_modes.tabletop import Config, TargetTracker, segment_with_support_fallback
from simulation_validation.evidence import digest, plain
from simulation_validation.initial_acquisition_roi import make_variant
from simulation_validation.initial_target_selection import tracker_class


def scene(centers):
    depth=np.full((489,653),.30,np.float32)
    for x,y in centers:depth[y-20:y+20,x-25:x+25]=.27
    transform=np.array([[0.,-1.,0.,0.],[0.,0.,1.,0.],[-1.,0.,0.,.30],[0.,0.,0.,1.]])
    return depth,(500.,500.,326.,244.),transform,Config()


@pytest.mark.parametrize('xy',[(115,115),(535,115),(115,375),(535,375)])
def test_offcenter_measured_foreground_enters_original_segmentation_and_selection(xy):
    args=scene([xy]);before=args[0].copy();cfg=asdict(args[3])
    assert not segment_with_support_fallback(*args).candidates
    revised,audit=make_variant(segment_with_support_fallback)
    result=revised(*args)
    assert len(result.candidates)==1
    selected,reason=tracker_class(TargetTracker)().choose(result,args[0].shape)
    assert selected is result.candidates[0] and reason=='acquired'
    assert np.array_equal(args[0],before) and asdict(args[3])==cfg
    assert audit['changed_ast_assignments']==1 and audit['original_locked_segment_retained']


def test_centered_and_locked_results_preserve_original_complete_output():
    args=scene([(326,244)]);revised,_=make_variant(segment_with_support_fallback)
    baseline=segment_with_support_fallback(*args);current=revised(*args)
    assert digest(plain(baseline))==digest(plain(current))
    anchor=baseline.candidates[0]
    kwargs=dict(anchor=anchor,last=anchor,reference_plane_base=baseline.plane_base)
    assert digest(plain(segment_with_support_fallback(*args,**kwargs)))==digest(plain(revised(*args,**kwargs)))


def test_ambiguity_edge_and_support_rejections_remain():
    revised,_=make_variant(segment_with_support_fallback);cls=tracker_class(TargetTracker)
    args=scene([(115,115),(535,375)]);result=revised(*args)
    assert len(result.candidates)==2
    assert cls().choose(result,args[0].shape)==(None,'ambiguous_interior_instances')
    args=scene([(55,115)]);result=revised(*args)
    assert cls().choose(result,args[0].shape)==(None,'initial_instance_outside_image_reserve')
    args=list(scene([]));args[0][:]=0
    for fn in (segment_with_support_fallback,revised):
        with pytest.raises(ValueError,match='insufficient_valid_depth'):fn(*args)
