# SIMTOFLY Precision Landing v0.3.3

## Scope

v0.3.3 adds an atomic Landing Guidance Interface between the v0.3.2 target
tracker and a future precision-landing controller. It does not implement or
enable vehicle control. MAVROS LandingTarget publication remains disabled.

## Architecture

Camera / CameraInfo -> ArUco PnP + exact-time TF2 -> TargetTracker
-> Landing Guidance Interface -> future controller (not connected)

## New interface

Topic: `/simtofly/landing_guidance`  
Type: `simtofly_precision_landing_msgs/msg/LandingGuidance`

- `header.stamp`: original accepted measurement timestamp, not publish time.
- `header.frame_id`: configured `target_frame` (default `base_link`).
- `valid`: true only for TRACKING, finite, fresh samples with a non-empty frame.
- `tracking_status`: stable constants declared in the message.
- `measurement_age_sec`: age measured using the ROS clock / simulation clock.
- `target_position` and `target_velocity`: from the same tracker estimate.
- `rejection_reason`: empty when valid; otherwise explains why the sample is invalid.

Consumers MUST ignore position and velocity whenever `valid == false`.
The legacy pose, velocity, and status topics remain available for compatibility.

## Timing and validity

The guidance interface updates at 50 Hz by default (`guidance_update_period_sec: 0.02`).
This is independent of the 2-second diagnostics timer. Tracker timeout is
checked on every guidance update, so LOST is surfaced within approximately one
guidance period after the configured loss timeout, subject to executor scheduling.

Freshness defaults to 0.15 s and future-stamp tolerance to 0.03 s. Both use
the node's ROS clock, which is configured as simulation time in the supplied
YAML. The measurement stamp is never refreshed by republishing.

## Frame / velocity semantics

The default frame is `base_link`, a moving vehicle frame. Therefore the
reported velocity is the derivative of target coordinates relative to that
moving frame. It is not an inertial/world-frame target velocity and must not
be interpreted as one by a future controller.

## Build

Build the interface package and Python package together from the ROS 2
workspace source directory:

```bash
cd ~/SIMTOFLY/ros2_ws
colcon build --symlink-install --packages-up-to simtofly_precision_landing
source install/setup.bash
```

Colcon discovers the sibling `simtofly_precision_landing_msgs` dependency
and builds it before the Python node package.

## Verification

Run the package tests after building:

```bash
colcon test --packages-select simtofly_precision_landing
colcon test-result --verbose
```

Runtime simulation verification is still required on the target Gazebo /
ROS 2 Humble environment. Unit tests do not certify flight or landing safety.
