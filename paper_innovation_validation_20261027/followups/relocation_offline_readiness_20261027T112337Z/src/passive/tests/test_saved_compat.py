import json
import numpy as np
from fixtures import fixture, messages, ros_bytes, save_fixture
from frames import ContractError, decode_ros_image, from_saved, prepare
from frozen_helpers import legacy
from common import Case


class SavedCompatibility(Case):
    def test_simulated_saved_ROS_NPY_round_trip_remains_simulated(self):
        e = fixture(); p = save_fixture(self.root/'saved_fixture', e)
        loaded = from_saved(p)
        self.assertEqual(loaded['source_kind'], 'synthetic_fixture')
        for n, a in loaded['arrays'].items(): np.testing.assert_array_equal(a, e['arrays'][n])
        self.assertEqual(prepare(loaded)['record']['advanced_parameters']['status'], 'unknown')

    def test_corrupt_original_ROS_file_refused_without_replacement(self):
        p = save_fixture(self.root/'saved_fixture', fixture())
        f = p/'depth_native.rosmsg'; f.write_bytes(b'broken')
        with self.assertRaises(ContractError): from_saved(p)

    def test_wire_parser_rejects_truncation_and_trailing_bytes(self):
        raw = ros_bytes(messages(fixture())['depth_native'])
        for bad in (raw[:10], raw[:-1], raw+b'x'):
            with self.assertRaises((ContractError, ValueError)): decode_ros_image(bad)

    def test_wire_parser_retains_padding_and_byte_order(self):
        m = messages(fixture())['depth_native']
        a = legacy.image_array(m); m.step += 2
        m.data = b''.join(a[i].tobytes()+b'xy' for i in range(a.shape[0]))
        observed = legacy.image_array(decode_ros_image(ros_bytes(m)))
        np.testing.assert_array_equal(observed, a)

    def test_unsafe_manifest_path_refused(self):
        p = save_fixture(self.root/'saved_fixture', fixture())
        (p/'manifest.json').write_text(json.dumps({'files': {'../outside': {'bytes': 0, 'sha256': '0'*64}}}))
        with self.assertRaises(ContractError): from_saved(p)
