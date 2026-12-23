import unittest
import numpy as np
from simtofly_precision_landing.aruco_flow_tracker import (
    SafetyConfig, SafetyState, SafetyStateManager, TrackingObservation, TrackingSource
)

class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.manager = SafetyStateManager(SafetyConfig(max_measurement_age_sec=.15, max_flow_anchor_age_sec=.20))
        self.corners = np.array([[10,10],[30,10],[30,30],[10,30]], dtype=np.float32)

    def test_fresh_aruco(self):
        o = TrackingObservation(1_000_000_000, TrackingSource.ARUCO, 0, self.corners, .8, True, 1_000_000_000)
        d = self.manager.evaluate(o, 1_050_000_000)
        self.assertEqual(d.state, SafetyState.VALID)
        self.assertTrue(d.descent_permitted)

    def test_flow_never_authorizes_default_descent(self):
        o = TrackingObservation(1_100_000_000, TrackingSource.OPTICAL_FLOW, 0, self.corners, .9, True, 1_000_000_000)
        d = self.manager.evaluate(o, 1_120_000_000)
        self.assertEqual(d.state, SafetyState.DEGRADED)
        self.assertFalse(d.descent_permitted)

    def test_stale(self):
        o = TrackingObservation(1_000_000_000, TrackingSource.ARUCO, 0, self.corners, .8, True, 1_000_000_000)
        self.assertEqual(self.manager.evaluate(o, 1_300_000_000).state, SafetyState.LOST)

    def test_future(self):
        o = TrackingObservation(1_200_000_000, TrackingSource.ARUCO, 0, self.corners, .8, True, 1_200_000_000)
        self.assertEqual(self.manager.evaluate(o, 1_000_000_000).state, SafetyState.INVALID)
