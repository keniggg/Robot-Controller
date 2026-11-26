"""Projection/eligibility unit tests; no synthetic grasp outcomes."""
import numpy as np
import pytest
from simulation_validation.centered_scene_catalog import place_from_pixel,project,interior_region,sample_pose,sample_placement

K=dict(width=640,height=480,fx=520.,fy=515.,cx=319.5,cy=239.5)


@pytest.mark.parametrize('angle',[-1.2,0.,1.1])
@pytest.mark.parametrize('pixel',[(320.,240.),(260.,210.),(380.,270.)])
def test_centering_is_derived_from_each_camera_pose(angle,pixel):
    ca,sa=np.cos(angle),np.sin(angle)
    rotation=np.array([[ca,-sa,0],[sa,ca,0],[0,0,1.]])
    origin=np.array([.13,-.21,.48])
    center=place_from_pixel(np,origin,rotation,K,pixel,.015)
    actual=project(np,center[None,:],origin,rotation,K)[0]
    assert np.allclose(actual,pixel,atol=1e-9)
    assert abs(center[2]-.015)<1e-12


def test_camera_looking_away_is_rejected_without_relocating_table():
    with pytest.raises(ValueError,match='CAMERA_NOT_LOOKING'):
        place_from_pixel(np,np.array([0.,0.,.5]),np.diag([1.,-1.,-1.]),K,(320,240),.015)


def test_target_behind_camera_rejected():
    with pytest.raises(ValueError,match='BEHIND_CAMERA'):
        project(np,np.array([[0.,0.,1.]]),np.zeros(3),np.eye(3),K)


def test_each_pose_receives_all_nine_image_regions():
    assert {interior_region(i) for i in range(9)}=={(x,y) for x in range(3) for y in range(3)}
    assert [interior_region(i) for i in range(9)]==[interior_region(i) for i in range(9,18)]


def test_resting_faces_are_not_confounded_with_image_columns_or_regions():
    for region in range(9):
        assert {sample_placement(np,1234,group*9+region,K)[1] for group in range(6)}=={0,1,2}
    for column in range(3):
        assert {sample_placement(np,1234,column+3*row,K)[1] for row in range(3)}=={0,1,2}


def test_sample_order_and_rejected_predecessors_do_not_change_later_scene():
    forward={i:sample_placement(np,1234,i,K) for i in range(54)}
    for i in [53,27,0,17,8]:
        pixel,face,yaw=sample_placement(np,1234,i,K)
        assert np.array_equal(pixel,forward[i][0])
        assert (face,yaw)==forward[i][1:]
    original=np.zeros(6);limits=np.array([[-1.,1.]]*6)
    assert np.array_equal(sample_pose(np,1234,3,original,limits),sample_pose(np,1234,3,original,limits))


def test_geometry_seed_changes_inputs_but_not_camera_or_physical_model():
    first=sample_placement(np,10,8,K);second=sample_placement(np,11,8,K)
    assert not np.array_equal(first[0],second[0])
    assert first[1]==second[1]
    assert first[2]!=second[2]
