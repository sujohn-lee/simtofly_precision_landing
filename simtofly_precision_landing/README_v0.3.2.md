# SIMTOFLY Precision Landing v0.3.2

Based on `simtofly_precision_landing` v0.3.1. This release adds a timestamp-aware
Target Tracker while preserving the existing image/CameraInfo synchronization,
gimbal interpolation, ArUco PnP, exact-image-time TF lookup, optical-flow
configuration, and disabled MAVROS LandingTarget output.

## New tracking outputs

- `/simtofly/target_tracking/pose` (`geometry_msgs/msg/PoseStamped`): filtered
  target position in the configured `target_frame`.
- `/simtofly/target_tracking/velocity` (`geometry_msgs/msg/TwistStamped`):
  alpha-beta estimate of the derivative of target-frame coordinates.
- `/simtofly/target_tracking/status` (`std_msgs/msg/String`): `UNINITIALIZED`,
  `TRACKING`, `OUTLIER_REJECTED`, or `LOST`.

Only a fresh ArUco PnP estimate that passes the existing safety checks and
exact-image-time TF lookup is allowed to update this tracker. Optical-flow-only
observations do not generate target-position measurements.

The filter rejects duplicate/out-of-order timestamps and non-finite positions,
uses a configurable innovation gate, and reinitializes after a tracking gap.
Its history is cleared on a detected simulation clock reset. Output messages
carry the accepted measurement timestamp; the node does not publish extrapolated
positions as if they were measurements.

### Important coordinate-frame limitation

The default `target_frame` remains `base_link`, matching v0.3.1. Therefore the
published velocity is the time derivative of coordinates expressed in the
moving `base_link` frame. It is an apparent relative-coordinate rate, not a
world-frame target velocity. A physically meaningful world-relative target
velocity requires a stable frame such as `odom` and a validated vehicle/TF
transform history. This release intentionally does not claim to provide that.

## Build and run

```bash
cd ~/SIMTOFLY/ros2_ws
source /opt/ros/humble/setup.bash
source ~/SIMTOFLY/gz_ws/install/setup.bash
colcon build --packages-select simtofly_precision_landing --symlink-install
source install/setup.bash
ros2 launch simtofly_precision_landing precision_landing.launch.py
```

## Safety status

`landing_target_publish_enabled` remains `false`. Enabling it is intentionally
blocked by the node until MAVLink frame semantics and vehicle response have
been validated. This release is a perception/tracking output stage only.
