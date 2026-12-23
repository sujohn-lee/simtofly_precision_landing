import math
import unittest

from simtofly_precision_landing.target_tracker import TargetTracker, TargetTrackStatus
from simtofly_precision_landing.landing_guidance_interface import (
    evaluate_guidance, status_to_code,
)


class LandingGuidanceInterfaceTests(unittest.TestCase):
    def setUp(self):
        self.tracker = TargetTracker()
        self.stamp = 10_000_000_000
        self.estimate = self.tracker.update((1.0, 2.0, 3.0), self.stamp)

    def evaluate(self, now_ns, **kwargs):
        return evaluate_guidance(
            self.estimate, self.tracker.status, now_ns, "base_link", **kwargs)

    def test_fresh_tracking_is_valid_and_keeps_measurement_stamp(self):
        result = self.evaluate(self.stamp + 50_000_000)
        self.assertTrue(result.valid)
        self.assertEqual(result.measurement_stamp_ns, self.stamp)
        self.assertAlmostEqual(result.measurement_age_sec, 0.05)
        self.assertEqual(result.position, (1.0, 2.0, 3.0))
        self.assertEqual(result.velocity, (0.0, 0.0, 0.0))
        self.assertEqual(result.rejection_reason, "")

    def test_stale_sample_is_invalid(self):
        result = self.evaluate(self.stamp + 160_000_000)
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "stale_measurement")

    def test_lost_status_is_invalid_even_before_age_gate(self):
        self.tracker.check_timeout(self.stamp + 360_000_000)
        result = evaluate_guidance(
            self.estimate, self.tracker.status, self.stamp + 360_000_000,
            "base_link")
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "tracking_status:LOST")

    def test_uninitialized_is_invalid(self):
        result = evaluate_guidance(
            None, TargetTrackStatus.UNINITIALIZED, self.stamp,
            "base_link")
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "uninitialized")
        self.assertEqual(result.measurement_stamp_ns, 0)

    def test_future_stamp_outside_tolerance_is_invalid(self):
        result = self.evaluate(self.stamp - 40_000_000)
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "future_measurement")

    def test_empty_frame_is_invalid(self):
        result = evaluate_guidance(
            self.estimate, self.tracker.status, self.stamp,
            "")
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "frame_id_empty")

    def test_tracking_disabled_is_invalid(self):
        result = evaluate_guidance(
            self.estimate, self.tracker.status, self.stamp,
            "base_link", enabled=False)
        self.assertFalse(result.valid)
        self.assertEqual(result.rejection_reason, "target_tracking_disabled")

    def test_status_codes_are_stable(self):
        self.assertEqual(status_to_code(TargetTrackStatus.TRACKING), 1)
        self.assertEqual(status_to_code(TargetTrackStatus.LOST), 4)


if __name__ == "__main__":
    unittest.main()
