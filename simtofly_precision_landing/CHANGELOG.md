# Changelog

## v0.3.3
- Add an atomic LandingGuidance ROS 2 message and publisher.
- Preserve the original measurement timestamp and calculate age from the ROS simulation clock.
- Decouple tracker timeout checks from the slow diagnostics timer with a 50 Hz guidance timer.
- Reject uninitialized, non-TRACKING, stale, future-dated, non-finite, disabled, and frameless guidance samples.
- Keep the legacy target tracking topics for compatibility; keep MAVROS LandingTarget publication disabled.

# Changelog

## 0.3.2

- Aligned the marker-length default to 0.50 m in the node, estimator, and YAML configuration, matching the SIMTOFLY landing-pad calibration established during v0.3.1 integration.
- Restored direct `sensor_msgs/Image` construction for annotated output to avoid the known CvBridge NumPy/OpenCV conversion incompatibility.
- Added a separate timestamp-aware alpha-beta TargetTracker for accepted, PnP-derived target positions after exact-image-time TF transformation.
- Added monotonic timestamp rejection, long-gap reinitialization, finite-value validation, and configurable innovation gating.
- Added filtered target pose, coordinate-frame velocity, and tracking status topics under `/simtofly/target_tracking/`.
- Added ROS-clock timeout handling and reset of target-tracking history on simulation clock resets.
- Tracking output is informational only; optical-flow observations cannot create target-position measurements, and MAVROS LandingTarget publication remains disabled.
- Velocity is the derivative of coordinates in `target_frame`; when `target_frame=base_link`, it is an apparent relative-coordinate rate, not world-frame target velocity.


## 0.3.1

- Added an annotated camera-image publisher (`/simtofly/debug/annotated_image` by default).
- Moved image conversion and the single tracker execution to the accepted Image callback, so visualization no longer waits for a CameraInfo match.
- Added a bounded observation cache keyed by the synchronizer's image sequence. The matched Image/CameraInfo pair reuses that exact observation; the tracker is never run a second time for the same image.
- Kept CameraInfo validation, timestamp-age checks, ArUco-only PnP authorization, exact-image-time TF lookup, and LandingTarget publication policy unchanged.
- Unmatched, overflowed, reset, stale, or invalidly paired images cannot create PnP/TF work. Debug output is display-only.
- Added `publish_debug_image` and `debug_image_topic` parameters.

## 0.3.0

- Initial timestamp-safe precision landing perception pipeline.
