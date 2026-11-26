"""Synthetic unit tests for the isolated, source-stamped linkage policy."""
import unittest

import numpy as np

from carton02_tracking import Measurement, StaticTracker, bbox_iou, depth_metrics, mask_iou


def measurement(i, stamp=None, shift=0, depth=.22):
    stamp = i * 67_000_000 if stamp is None else stamp
    mask = np.zeros((50, 50), dtype=bool)
    mask[5:10, 5+shift:10+shift] = True
    return Measurement(str(i), i, stamp, mask, (7., 7. + shift), (5 + shift, 5, 5, 5), depth)


def feed(tracker, index, candidate=True, stamp=None, shift=0, depth=.22):
    stamp = index * 67_000_000 if stamp is None else stamp
    item = measurement(index, stamp, shift, depth) if candidate else None
    return tracker.update(str(index), index, stamp, item)


class TrackingTests(unittest.TestCase):
    def test_initial_detection_and_adjacent_match(self):
        tracker = StaticTracker("test")
        first = feed(tracker, 0)
        next_frame = feed(tracker, 1)
        self.assertEqual(first["state"], "observed")
        self.assertTrue(first["new_track"])
        self.assertEqual(next_frame["association"]["gap_frames"], 0)
        self.assertEqual(next_frame["association"]["mask_iou"], 1.0)
        self.assertEqual(next_frame["track_age_s"], .067)

    def test_blank_burst_never_initializes(self):
        tracker = StaticTracker("test")
        for index in range(10):
            result = feed(tracker, index, candidate=False)
            self.assertEqual(result["state"], "no_detection")
            self.assertFalse(result["fresh_observation"])
            self.assertIsNone(result["last_observed_frame_id"])
            self.assertIsNone(result["observation_age_s"])
            self.assertIsNone(result["track_id"])

    def test_one_missing_frame_preserves_internal_state_only(self):
        tracker = StaticTracker("test")
        first = feed(tracker, 0)
        miss = feed(tracker, 1, candidate=False)
        good = feed(tracker, 2)
        self.assertEqual(miss["state"], "coasting")
        self.assertTrue(miss["predicted_state"])
        self.assertFalse(miss["fresh_observation"])
        self.assertEqual(miss["last_observed_frame_id"], "0")
        self.assertEqual(miss["observation_age_s"], .067)
        self.assertFalse({"mask", "bbox", "center", "depth"} & miss.keys())
        self.assertEqual(good["track_id"], first["track_id"])
        self.assertTrue(good["same_track_recovery"])
        self.assertEqual(good["observation_age_s"], 0.)

    def test_second_missing_frame_loses_and_next_detection_restarts(self):
        tracker = StaticTracker("test")
        first = feed(tracker, 0)
        feed(tracker, 1, candidate=False)
        lost = feed(tracker, 2, candidate=False)
        feed(tracker, 3, candidate=False)
        next_track = feed(tracker, 4)
        self.assertEqual(lost["state"], "lost")
        self.assertTrue(lost["loss_event"])
        self.assertEqual(lost["observation_age_s"], .134)
        self.assertIsNone(lost["track_age_s"])
        self.assertNotEqual(first["track_id"], next_track["track_id"])
        self.assertTrue(next_track["new_track"])
        self.assertFalse(next_track["same_track_recovery"])

    def test_age_deadline_prevents_prolonged_coast(self):
        tracker = StaticTracker("test")
        feed(tracker, 0)
        result = feed(tracker, 1, candidate=False, stamp=151_000_000)
        self.assertEqual(result["state"], "lost")
        self.assertEqual(result["state_reason"], "previous_track_expired")

    def test_disjoint_candidate_does_not_become_fresh_observation(self):
        tracker = StaticTracker("test")
        feed(tracker, 0)
        outlier = feed(tracker, 1, shift=30)
        self.assertFalse(outlier["fresh_observation"])
        self.assertEqual(outlier["state_reason"], "candidate_outside_association_gates")
        self.assertEqual(outlier["last_observed_frame_id"], "0")

    def test_reject_backward_or_dropped_time_records(self):
        tracker = StaticTracker("test")
        feed(tracker, 0)
        with self.assertRaises(ValueError):
            feed(tracker, 2)
        with self.assertRaises(ValueError):
            feed(tracker, 1, stamp=0)

    def test_mask_and_bbox_overlap_match_small_integer_fixture(self):
        a, b = measurement(0), measurement(1, shift=2)
        self.assertAlmostEqual(mask_iou(a.mask, b.mask), 3 / 7)
        self.assertAlmostEqual(bbox_iou(a.bbox, b.bbox), 3 / 7)

    def test_visible_centroid_and_depth_denominator(self):
        mask = np.ones((2, 2), dtype=bool)
        support = np.array([[True, True], [True, False]])
        depth = np.array([[1., 0.], [1.2, 2.]])
        valid = depth > 0
        k = np.eye(3)
        median, count, supported, xyz = depth_metrics(mask, support, depth, valid, k)
        self.assertEqual((count, supported), (2, 3))
        self.assertAlmostEqual(median, 1.1)
        np.testing.assert_allclose(xyz, [0., .6, 1.1])


if __name__ == "__main__":
    unittest.main()
