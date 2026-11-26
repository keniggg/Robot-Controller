"""Optical-window modeling must not make unrelated obstacles transparent."""
import numpy as np
import pytest
from .nominal_camera import is_own_optical_plate


@pytest.fixture
def profile():
    return dict(rotation_A_from_vendor_mesh=np.eye(3).tolist(),
        translation_A_from_vendor_mesh_m=[0,0,0],optical_plate_vendor_z_interval_m=[-.0011,.001])


def test_only_own_front_optical_plate(profile):
    assert is_own_optical_plate(np,profile,'Link6',[.009,0,-.0001])
    for name in ('diagnostic_target','Link7','Link8','detected_support','world'):
        assert not is_own_optical_plate(np,profile,name,[.009,0,-.0001])


@pytest.mark.parametrize('point',[[.009,0,.003],[.009,0,-.010],[.022,0,0],[0,.022,0],[float('nan'),0,0]])
def test_case_walls_and_nonfinite_points_remain_opaque(profile,point):
    assert not is_own_optical_plate(np,profile,'Link6',point)


def test_frame_covariance(profile):
    rotation=np.array([[0,0,1],[0,1,0],[-1,0,0.]])
    translation=np.array([.2,-.3,.4])
    profile.update(rotation_A_from_vendor_mesh=rotation.tolist(),translation_A_from_vendor_mesh_m=translation.tolist())
    assert is_own_optical_plate(np,profile,'Link6',rotation@np.array([.009,0,0])+translation)
    assert not is_own_optical_plate(np,profile,'Link6',rotation@np.array([.009,0,.005])+translation)
