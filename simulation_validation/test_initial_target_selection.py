"""Synthetic policy tests only; live sensor/physics outcomes are separate."""
import numpy as np
import pytest
from alicia_grasp_modes.tabletop import TargetTracker,Candidate,Segmentation
from simulation_validation.initial_target_selection import tracker_class


def candidate(x,y,position=None):
    mask=np.zeros((480,640),np.uint8);mask[y-10:y+10,x-15:x+15]=255
    position=np.array(position if position is not None else [.1,0.,.02])
    return Candidate(mask,np.array([x,y]),(x-15,y-10,30,20),position,position.copy(),
                     np.array([.03,.02,.01]),.2,.9,{},np.eye(3))


def result(*candidates):return Segmentation(list(candidates),np.array([0.,0.,1.,0.]),{})


@pytest.mark.parametrize('xy',[(128,100),(320,100),(512,100),(128,240),(512,240),(128,380),(320,380),(512,380)])
def test_unique_interior_proposal_keeps_original_candidate_and_plane(xy):
    c=candidate(*xy);frame=result(c);original=TargetTracker()
    assert original.choose(frame,c.mask.shape)==(None,'no_center_instance')
    tracker=tracker_class(TargetTracker)();selected,reason=tracker.choose(frame,c.mask.shape)
    assert selected is c and reason=='acquired'
    assert np.array_equal(tracker.plane_base,frame.plane_base)
    assert tracker.config.center_radius_fraction==original.config.center_radius_fraction


def test_ambiguity_truncation_and_loss_are_not_relaxed():
    cls=tracker_class(TargetTracker)
    tracker=cls();frame=result(candidate(128,100),candidate(512,380))
    assert tracker.choose(frame,(480,640))==(None,'ambiguous_interior_instances')
    assert tracker.anchor is None
    assert cls().choose(result(candidate(50,100)),(480,640))==(None,'initial_instance_outside_image_reserve')
    c=candidate(320,100);c.mask[0,0]=255
    assert cls().choose(result(c),(480,640))[0] is None
    c=candidate(320,100);tracker=cls();assert tracker.choose(result(c),(480,640))[0] is c
    tracker.unavailable()
    assert tracker.choose(result(c),(480,640))==(None,'target_lost_requires_new_generation')
    tracker.reset();assert tracker.choose(result(c),(480,640))[0] is c
    assert tracker.choose(result(c,c),(480,640))==(None,'ambiguous_locked_instances')


def test_original_center_selection_and_center_ambiguity_unchanged():
    cls=tracker_class(TargetTracker)
    centered=candidate(320,240)
    assert cls().choose(result(centered),(480,640))[0] is centered
    frame=result(centered,candidate(330,240))
    assert cls().choose(frame,(480,640))==TargetTracker().choose(frame,(480,640))
