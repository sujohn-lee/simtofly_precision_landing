"""Timestamp-aware alpha-beta tracker for target positions in a declared frame.

Velocity is the derivative of coordinates in that frame. If the frame is
base_link, it is an apparent relative-coordinate rate, not a world velocity.
"""
from dataclasses import dataclass
from enum import Enum
import math

import numpy as np


class TargetTrackStatus(str, Enum):
    UNINITIALIZED = "UNINITIALIZED"
    TRACKING = "TRACKING"
    OUTLIER_REJECTED = "OUTLIER_REJECTED"
    PREDICTED = "PREDICTED"
    LOST = "LOST"


@dataclass(frozen=True)
class TargetTrackEstimate:
    stamp_ns: int
    position: tuple
    velocity: tuple
    status: TargetTrackStatus
    innovation_m: float
    measurement_accepted: bool


class TargetTracker:
    """Constant-velocity alpha-beta filter driven only by timestamped measurements."""

    def __init__(self, alpha=0.65, beta=0.12, max_innovation_m=1.0,
                 max_track_gap_sec=0.50, loss_timeout_sec=0.35):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        if not 0.0 <= beta <= 1.0:
            raise ValueError("beta must be in [0, 1]")
        if max_innovation_m <= 0 or max_track_gap_sec <= 0 or loss_timeout_sec <= 0:
            raise ValueError("tracker distances and timeouts must be positive")
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.max_innovation_m = float(max_innovation_m)
        self.max_track_gap_ns = int(max_track_gap_sec * 1e9)
        self.loss_timeout_ns = int(loss_timeout_sec * 1e9)
        self.reset()

    def reset(self):
        self._position = None
        self._velocity = np.zeros(3, dtype=np.float64)
        self._stamp_ns = None
        self._status = TargetTrackStatus.UNINITIALIZED
        self._last_innovation = 0.0

    @property
    def status(self):
        return self._status

    @property
    def last_stamp_ns(self):
        return self._stamp_ns

    def update(self, position, stamp_ns):
        stamp_ns = int(stamp_ns)
        measurement = np.asarray(position, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(measurement)):
            return None
        if stamp_ns <= 0:
            return None

        if self._position is None:
            self._position = measurement.copy()
            self._velocity[:] = 0.0
            self._stamp_ns = stamp_ns
            self._status = TargetTrackStatus.TRACKING
            self._last_innovation = 0.0
            return self._estimate(stamp_ns, 0.0, True)

        # Never rewind or fuse duplicate/out-of-order measurements.
        if stamp_ns <= self._stamp_ns:
            return None
        dt_ns = stamp_ns - self._stamp_ns
        if dt_ns > min(self.max_track_gap_ns, self.loss_timeout_ns):
            # A long gap breaks velocity continuity; safely reinitialize.
            self._position = measurement.copy()
            self._velocity[:] = 0.0
            self._stamp_ns = stamp_ns
            self._status = TargetTrackStatus.TRACKING
            self._last_innovation = 0.0
            return self._estimate(stamp_ns, 0.0, True)

        dt = dt_ns / 1e9
        predicted = self._position + self._velocity * dt
        residual = measurement - predicted
        innovation = float(np.linalg.norm(residual))
        self._last_innovation = innovation
        if not math.isfinite(innovation) or innovation > self.max_innovation_m:
            self._status = TargetTrackStatus.OUTLIER_REJECTED
            return self._estimate(self._stamp_ns, innovation, False)

        self._position = predicted + self.alpha * residual
        self._velocity = self._velocity + (self.beta / dt) * residual
        self._stamp_ns = stamp_ns
        self._status = TargetTrackStatus.TRACKING
        return self._estimate(stamp_ns, innovation, True)

    def check_timeout(self, now_ns):
        if self._position is None:
            self._status = TargetTrackStatus.UNINITIALIZED
        elif int(now_ns) - self._stamp_ns > self.loss_timeout_ns:
            self._status = TargetTrackStatus.LOST
        return self._estimate(self._stamp_ns, self._last_innovation, False) if self._position is not None else None

    def _estimate(self, stamp_ns, innovation, accepted):
        return TargetTrackEstimate(
            int(stamp_ns), tuple(float(x) for x in self._position),
            tuple(float(x) for x in self._velocity), self._status,
            float(innovation), bool(accepted))
