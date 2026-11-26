"""Scenario-input contracts only; these tests are not physics evidence."""
import copy
import math

import pytest

from simulation_validation.regular_box_scenarios import make_cases, validate_case


def test_seed_reproducible_and_three_stable_faces_cover_width_height():
    cases=make_cases(20261104,9)
    assert cases==make_cases(20261104,9)
    assert cases!=make_cases(20261105,9)
    assert {c['resting_face_pair'] for c in cases}=={0,1,2}
    assert len({tuple(c['position_m']+c['quaternion_xyzw']) for c in cases})==9
    for c in cases:
        validate_case(c)
        assert sorted(c['size_xyz_m'])==[.03,.04,.08]
        assert min(c['size_xyz_m'][:2])<=.04
        assert c['position_m'][2]==c['size_xyz_m'][2]/2
        assert c['eligibility']=='not_checked'


@pytest.mark.parametrize('count',[0,25,True,1.5])
def test_no_unbounded_batch(count):
    with pytest.raises(ValueError):make_cases(count=count)


@pytest.mark.parametrize('edit',[
    {'opaque':False}, {'physical_gripper_max_gap_m':.04},
    {'object_graspable_side_limit_m':.05}, {'lift_tested':True},
    {'size_xyz_m':[.08,.041,.041]}, {'size_xyz_m':[.08,math.nan,.03]},
    {'position_m':[0.,0.,-.1]}, {'quaternion_xyzw':[0.,0.,0.,2.]},
    {'rgba':[.72,.52,.28,.5]},
])
def test_reject_invalid_or_scope_changing_inputs(edit):
    case=copy.deepcopy(make_cases()[0]);case.update(edit)
    with pytest.raises(ValueError):validate_case(case)
def test_confirmed_A_cannot_fall_back_to_B_physics(tmp_path):
    from simulation_validation.regular_box_scenarios import prepare_generated_context, make_cases
    import pytest
    destination=tmp_path/'must_not_be_created'
    with pytest.raises(RuntimeError,match='confirmed_A_model_required'):
        prepare_generated_context(destination,make_cases(count=1)[0],'mujoco-unused',tmp_path/'unused.json')
    assert not destination.exists()

