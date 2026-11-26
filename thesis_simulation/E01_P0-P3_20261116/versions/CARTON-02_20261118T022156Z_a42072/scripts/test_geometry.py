"""Unit tests of projection and residual software. No camera accuracy claims."""
import unittest

import numpy as np

from measure_geometry import apply, backproject, compare_corner_rows, intersect, project


class OpticalGeometry(unittest.TestCase):
    def setUp(self):
        self.K = np.array([[400., 0, 323], [0, 398, 252], [0, 0, 1.]])

    def test_pinhole_round_trip(self):
        points = np.array([[.01, .06, .21], [-.04, .03, .23], [0., -.01, .16]])
        uv = project(points, self.K)
        np.testing.assert_allclose(points, backproject(uv, points[:, 2], self.K), atol=1e-12)

    def test_plane_intersection_axial_depth(self):
        uv = np.array([[323, 252], [280, 100.]])
        points = intersect(uv,self.K,np.array([0,0,-1]),.2)
        np.testing.assert_allclose(points[:, 2], [.2, .2])
        np.testing.assert_allclose(uv, project(points,self.K))

    def test_transform_directions(self):
        T_base_A = np.array([[0,-1,0,.2],[1,0,0,.01],[0,0,1,.02],[0,0,0,1.]])
        T_base_B = np.eye(4)
        T_base_B[:3, 3] = [.17,.015,-.01]
        a = np.array([[.015,.02,.16]])
        b = apply(np.linalg.inv(T_base_B)@T_base_A,a)
        np.testing.assert_allclose(b,[[.01,.01,.19]],atol=1e-12)

    def test_residual_sign_and_norm(self):
        a=np.zeros((1,2))
        b_manual=np.array([[15,11.]])
        b_projected=np.array([[12,15.]])
        result, = compare_corner_rows({"A":a,"B":b_manual},b_projected,
                                      np.array([[.12,.15,.22]]),b_projected)
        self.assertEqual(result["B_residual_dx_px"], -3)
        self.assertEqual(result["B_residual_dy_px"], 4)
        self.assertEqual(result["B_residual_norm_px"], 5)
        self.assertEqual(result["pixel_domain"], "rectified_653x489")

    def test_rejects_non_visible_optical_plane(self):
        with self.assertRaises(ValueError):
            project(np.array([[.1,.2,-.3]]),self.K)


if __name__ == "__main__":
    unittest.main()
