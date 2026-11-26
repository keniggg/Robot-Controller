import copy
from frames import ContractError, prepare
from fixtures import fixture
from common import Case


class CaptureBinding(Case):
    def test_all_six_planes_share_original_identity(self):
        e = fixture(); r = prepare(e)['record']
        self.assertEqual(r['capture_id'], e['upstream_metadata']['capture_id'])
        self.assertEqual(len(r['planes']), 6)
        self.assertTrue(all(p['capture_id'] == r['capture_id'] for p in r['planes'].values()))
        self.assertFalse(r['physical_accuracy_verified'])

    def test_mixed_processed_pixels_rejected_even_with_same_stamp(self):
        e = fixture(); e['arrays']['depth_processed'] = e['arrays']['depth_processed'].copy()
        e['arrays']['depth_processed'][0, 0] = 99
        with self.assertRaisesRegex(ContractError, 'same pair'):
            prepare(e)

    def test_wrong_capture_activation_or_sdk_frame_rejected(self):
        for field in ('capture_id', 'geometry_activation_stamp_ns', 'frame_number'):
            with self.subTest(field=field):
                e = fixture()
                if field == 'frame_number': e['upstream_metadata']['device_frames']['color'][field] += 1
                else: e['upstream_metadata'][field] = 'incorrect'
                with self.assertRaises(ContractError): prepare(e)

    def test_no_processed_native_substitution_or_missing_plane(self):
        for name in ('depth_native', 'depth_aligned_unfiltered', 'rgb'):
            e = fixture(); del e['arrays'][name]
            with self.assertRaises(ContractError): prepare(e)

    def test_preserves_carton_and_saved_baseline_without_relabeling(self):
        for mode, preset in [('carton', 'saved_baseline'), ('unknown', 'saved_baseline'), ('unknown', 'high_accuracy')]:
            e = fixture(mode=mode, preset=preset)
            r = prepare(e)['record']['actual_profile']['value']['mode_depth_preset']
            self.assertEqual((r['mode'], r['preset']), (mode, preset))

    def test_provenance_not_implicitly_promoted(self):
        e = fixture(); e.pop('source_kind')
        with self.assertRaises(ContractError): prepare(e)

    def test_explicit_fixture_cannot_be_relabelled_saved_real_or_live(self):
        for kind in ('legacy_saved','live_observer'):
            e = fixture(with_evidence=False); e['source_kind'] = kind
            with self.assertRaisesRegex(ContractError,'cannot be promoted'): prepare(e)
