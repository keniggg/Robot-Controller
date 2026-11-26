import numpy as np
from frames import ContractError, prepare
from fixtures import fixture
from common import Case


class CameraModels(Case):
    def test_each_plane_uses_own_model_and_original_unit(self):
        for shape, unit in [((3, 4), .0001), ((6, 11), .00037), ((9, 7), .001)]:
            f = prepare(fixture(shape=shape, unit=unit))
            p = f['record']['planes']
            self.assertNotEqual(p['depth_native']['K'], p['depth_aligned_unfiltered']['K'])
            self.assertNotEqual(p['color_native']['shape'][:2], p['rgb']['shape'][:2])
            self.assertEqual(p['color_native']['distortion']['model'], 'inverse_brown_conrady')
            self.assertEqual(p['rgb']['distortion']['model'], 'none')
            for name in ('depth_native', 'depth_aligned_unfiltered', 'depth_rectified_unfiltered', 'depth_processed'):
                self.assertEqual(p[name]['depth_scale_m_per_unit'], unit)
            self.assertEqual(p['depth_native']['header_frame_id'], 'camera_depth_optical_frame')
            self.assertEqual(p['rgb']['header_frame_id'], 'camera_link')
            self.assertEqual(p['rgb']['intrinsics_axes_frame'], 'camera_color_optical_frame')

    def test_numerical_validity_and_observable_canvas_separate(self):
        f = prepare(fixture())
        domain, valid = f['masks']['domain_depth_processed'], f['masks']['valid_depth_processed']
        self.assertFalse(domain[0].any())
        self.assertGreater(int((domain & ~valid).sum()), 0)

    def test_missing_domain_stays_unknown(self):
        e = fixture(); e['upstream_metadata']['profile']['rectification'].pop('rgb_valid_mask_zlib_base64')
        f = prepare(e)
        self.assertEqual(f['record']['planes']['rgb']['domain_status'], 'unknown')
        self.assertNotIn('domain_rgb', f['masks'])

    def test_wrong_K_or_corrupt_domain_bitmap_rejected(self):
        for field in ('model', 'bitmap'):
            e = fixture()
            if field == 'model': e['upstream_metadata']['profile']['geometry_intrinsics']['width'] += 1
            else: e['upstream_metadata']['profile']['rectification']['rgb_valid_mask_sha256'] = '0'*64
            with self.assertRaises((ContractError, ValueError)): prepare(e)

    def test_wrong_or_non_finite_depth_units_rejected(self):
        for unit in (0, -1, True, float('nan'), float('inf')):
            e = fixture(); e['upstream_metadata']['depth_scale_m_per_unit'] = unit
            with self.assertRaises((ContractError, ValueError)): prepare(e)
