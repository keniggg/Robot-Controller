import json
import numpy as np
from frames import ContractError, PLANES, prepare
from fixtures import fixture
from common import Case


class PlaneIntegrity(Case):
    def test_zero_values_precision_and_all_six_outputs_unchanged(self):
        e = fixture(shape=(7, 9))
        s = self.session(); self.assertTrue(s.submit(e)); s.close()
        r = self.read_record(s)
        index = json.loads((s.root/'frames_index.json').read_text())[0]
        folder = s.root/index['folder']
        for name in PLANES:
            a = np.load(str(folder/(name+'.npy')), allow_pickle=False)
            self.assertEqual(a.dtype, e['arrays'][name].dtype)
            np.testing.assert_array_equal(a, e['arrays'][name])
            if a.ndim == 2:
                self.assertEqual(r['planes'][name]['zero_count'], int((a == 0).sum()))
                np.testing.assert_array_equal(np.load(str(folder/('valid_'+name+'.npy')), allow_pickle=False), a > 0)
        self.assertIn(65535, e['arrays']['depth_native'])

    def test_snapshot_cannot_change_when_caller_mutates_input(self):
        e = fixture(); f = prepare(e)
        original = f['arrays']['depth_native'].copy()
        e['arrays']['depth_native'][:] = 12
        np.testing.assert_array_equal(f['arrays']['depth_native'], original)
        with self.assertRaises(ValueError): f['arrays']['depth_native'].setflags(write=True)

    def test_float_or_signed_depth_not_reinterpreted_as_z16(self):
        for dtype in (np.float32, np.int16, np.uint8):
            e = fixture(); e['arrays']['depth_native'] = e['arrays']['depth_native'].astype(dtype)
            with self.assertRaises(ContractError): prepare(e)

    def test_metadata_does_not_authorize_any_filter_replay(self):
        e = fixture(); f = prepare(e)
        self.assertFalse(f['record']['exact_filter_replay_claimed'])
        self.assertFalse(f['record']['budget_assigns_independent_samples'])
