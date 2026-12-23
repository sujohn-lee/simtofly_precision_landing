import unittest
from simtofly_precision_landing.target_tracker import TargetTracker, TargetTrackStatus


class TargetTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = TargetTracker(alpha=0.65, beta=0.12,
                                     max_innovation_m=0.8,
                                     max_track_gap_sec=0.5,
                                     loss_timeout_sec=0.35)

    def test_initializes_from_measurement(self):
        result = self.tracker.update((1.0, 2.0, 3.0), 1_000_000_000)
        self.assertTrue(result.measurement_accepted)
        self.assertEqual(result.position, (1.0, 2.0, 3.0))
        self.assertEqual(result.status, TargetTrackStatus.TRACKING)

    def test_filters_consecutive_measurements(self):
        self.tracker.update((0.0, 0.0, 0.0), 1_000_000_000)
        result = self.tracker.update((0.1, 0.0, 0.0), 1_100_000_000)
        self.assertTrue(result.measurement_accepted)
        self.assertGreater(result.position[0], 0.0)
        self.assertLess(result.position[0], 0.1)
        self.assertGreater(result.velocity[0], 0.0)

    def test_rejects_out_of_order_and_duplicate_stamps(self):
        self.tracker.update((0.0, 0.0, 0.0), 2_000_000_000)
        self.assertIsNone(self.tracker.update((0.1, 0.0, 0.0), 2_000_000_000))
        self.assertIsNone(self.tracker.update((0.1, 0.0, 0.0), 1_900_000_000))

    def test_rejects_large_innovation_without_advancing_time(self):
        self.tracker.update((0.0, 0.0, 0.0), 1_000_000_000)
        result = self.tracker.update((2.0, 0.0, 0.0), 1_100_000_000)
        self.assertFalse(result.measurement_accepted)
        self.assertEqual(result.status, TargetTrackStatus.OUTLIER_REJECTED)
        self.assertEqual(self.tracker.last_stamp_ns, 1_000_000_000)

    def test_long_gap_reinitializes_velocity(self):
        self.tracker.update((0.0, 0.0, 0.0), 1_000_000_000)
        result = self.tracker.update((3.0, 0.0, 0.0), 1_600_000_000)
        self.assertTrue(result.measurement_accepted)
        self.assertEqual(result.position, (3.0, 0.0, 0.0))
        self.assertEqual(result.velocity, (0.0, 0.0, 0.0))

    def test_timeout_marks_lost(self):
        self.tracker.update((0.0, 0.0, 0.0), 1_000_000_000)
        result = self.tracker.check_timeout(1_400_000_000)
        self.assertEqual(result.status, TargetTrackStatus.LOST)

    def test_rejects_non_finite_measurement(self):
        self.assertIsNone(self.tracker.update((float('nan'), 0.0, 0.0), 1_000_000_000))


if __name__ == '__main__':
    unittest.main()
