"""Initial roll sampling retains gravity, supports, and original scene checks."""
from types import SimpleNamespace as NS
import math
import numpy as np
import pytest

from simulation_validation.view_initialization_study import gravity_alignment,robot_contacts,roll_policy


def test_legacy_direction_only_policy_remains_explicit_default():
    assert roll_policy({})=='optical_direction_only'
    assert roll_policy({'initialization_roll_policy':'horizontal_jaw_axis_v1'})=='horizontal_jaw_axis_v1'
    with pytest.raises(ValueError):roll_policy({'initialization_roll_policy':'ignore_gravity'})


@pytest.mark.parametrize('angle',[-2.,-.3,0.,.7,2.8])
def test_alignment_is_coordinate_invariant_and_gravity_magnitude_independent(angle):
    rotation=np.array([[1.,0.,0.],[0.,math.cos(angle),-math.sin(angle)],[0.,math.sin(angle),math.cos(angle)]])
    axis=np.array([.8,0.,.6]);gravity=np.array([0.,0.,-9.81])
    assert gravity_alignment(np,axis,gravity)==pytest.approx(-.6)
    assert gravity_alignment(np,rotation@axis,rotation@gravity)==pytest.approx(-.6)
    assert gravity_alignment(np,axis,gravity*3)==pytest.approx(-.6)
    assert gravity_alignment(np,rotation@np.array([1.,0.,0.]),rotation@gravity)==pytest.approx(0.)


@pytest.mark.parametrize('axis,gravity',[
    ([0.,0.,0.],[0.,0.,-9.81]),([2.,0.,0.],[0.,0.,-9.81]),
    ([1.,0.,0.],[0.,0.,0.]),([1.,0.,float('nan')],[0.,0.,-9.81]),
    ([1.,0.],[0.,0.,-9.81]),([1.,0.,0.],[0.,0.,float('inf')])])
def test_corrupt_orientation_inputs_cannot_be_scored_as_horizontal(axis,gravity):
    with pytest.raises(ValueError):gravity_alignment(np,axis,gravity)


def test_initial_robot_contacts_reject_microscopic_overlap_and_positive_margin_contacts():
    # Placeholder object placement is unresolved until the later frozen catalog.
    names={1:'Link1',2:'Link5',3:'detected_support',4:'diagnostic_target'}
    mj=NS(mjtObj=NS(mjOBJ_BODY=1),mj_id2name=lambda model,kind,i:names[i])
    model=NS(geom_bodyid=[1,2,3,4])
    data=NS(contact=[NS(geom1=0,geom2=1,dist=-1.4e-5),NS(geom1=1,geom2=2,dist=1e-6),
                     NS(geom1=3,geom2=2,dist=-.001),NS(geom1=3,geom2=0,dist=-.001)])
    before=[vars(x).copy() for x in data.contact]
    result=robot_contacts(mj,model,data,4)
    assert [row['bodies'] for row in result]==[['Link1','Link5'],['Link5','detected_support']]
    assert [row['distance_m'] for row in result]==[-1.4e-5,1e-6]
    assert [vars(x) for x in data.contact]==before
