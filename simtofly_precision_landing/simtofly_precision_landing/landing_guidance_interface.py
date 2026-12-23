"""Freshness and consistency gate for the v0.3.3 landing-guidance contract.

The tracker estimate is a single atomic sample: position, velocity and stamp
always originate from the same TargetTrackEstimate. When frame_id is base_link,
velocity is the derivative of relative coordinates in that moving frame, not
an inertial/world-frame target velocity.
"""
from dataclasses import dataclass
import math

from .target_tracker import TargetTrackStatus


_STATUS_CODES = {
    TargetTrackStatus.UNINITIALIZED.value: 0,
    TargetTrackStatus.TRACKING.value: 1,
    TargetTrackStatus.OUTLIER_REJECTED.value: 2,
    TargetTrackStatus.PREDICTED.value: 3,
    TargetTrackStatus.LOST.value: 4,
}


@dataclass(frozen=True)
class GuidanceSnapshot:
    valid: bool
    tracking_status: str
    measurement_stamp_ns: int
    measurement_age_sec: float
    frame_id: str
    position: tuple
    velocity: tuple
    rejection_reason: str


def status_to_code(status):
    name = getattr(status, "value", str(status))
    return _STATUS_CODES.get(name, 0)


def evaluate_guidance(estimate, status, now_ns, frame_id,
                      max_age_sec=0.15, future_tolerance_sec=0.03,
                      enabled=True):
    """Evaluate one tracker sample without refreshing its measurement stamp."""
    status_name = getattr(status, "value", str(status))
    stamp_ns = int(estimate.stamp_ns) if estimate is not None else 0
    position = tuple(float(v) for v in estimate.position) if estimate is not None else (0.0, 0.0, 0.0)
    velocity = tuple(float(v) for v in estimate.velocity) if estimate is not None else (0.0, 0.0, 0.0)
    age_sec = (int(now_ns) - stamp_ns) / 1e9 if stamp_ns > 0 else -1.0

    reason = ""
    if not enabled:
        reason = "target_tracking_disabled"
    elif not str(frame_id).strip():
        reason = "frame_id_empty"
    elif estimate is None or stamp_ns <= 0:
        reason = "uninitialized"
    elif status_name != TargetTrackStatus.TRACKING.value:
        reason = "tracking_status:" + status_name
    elif not all(math.isfinite(v) for v in position + velocity):
        reason = "non_finite_estimate"
    elif age_sec < -float(future_tolerance_sec):
        reason = "future_measurement"
    elif age_sec > float(max_age_sec):
        reason = "stale_measurement"

    return GuidanceSnapshot(
        valid=(reason == ""),
        tracking_status=status_name,
        measurement_stamp_ns=stamp_ns,
        measurement_age_sec=age_sec,
        frame_id=str(frame_id),
        position=position,
        velocity=velocity,
        rejection_reason=reason,
    )
