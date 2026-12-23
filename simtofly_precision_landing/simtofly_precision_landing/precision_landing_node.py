import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import String
from simtofly_precision_landing_msgs.msg import LandingGuidance
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from .aruco_flow_tracker import ArucoFlowTracker, SafetyState, SafetyStateManager, TrackingSource
from .aruco_pose_estimator import ArucoPoseEstimator
from .clock_monitor import ClockMonitor
from .gimbal_state_manager import GimbalStateManager
from .sensor_synchronizer import SensorSynchronizer, get_stamp_ns
from .timestamp_manager import TimestampManager, stamp_to_ns
from .target_tracker import TargetTracker


class PrecisionLandingNode(Node):
    def __init__(self):
        super().__init__("simtofly_precision_landing")
        defaults = {
            "image_topic": "/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image",
            "camera_info_topic": "/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/camera_info",
            "gimbal_joint_states_topic": "/joint_states",
            "expected_image_frame_id": "pitch_link",
            "debug_image_topic": "/simtofly/debug/annotated_image",
            "publish_debug_image": True,
            "use_optical_flow": True,
            "image_queue_size": 10,
            "camera_info_queue_size": 20,
            "camera_info_max_delta_sec": 0.05,
            "max_image_age_sec": 0.50,
            "future_stamp_tolerance_sec": 0.03,
            "unmatched_image_timeout_sec": 0.20,
            "gimbal_joint_names": ["gimbal_yaw_joint", "gimbal_roll_joint", "gimbal_pitch_joint"],
            "gimbal_max_bracket_sec": 0.08,
            "gimbal_history_sec": 2.0,
            "gimbal_max_samples": 500,
            "diagnostics_period_sec": 2.0,
            "marker_length_m": 0.50,
            "max_reprojection_error_px": 3.0,
            "min_marker_distance_m": 0.05,
            "max_marker_distance_m": 30.0,
            "camera_optical_frame": "camera_optical_frame",
            "target_frame": "base_link",
            "tf_wait_timeout_sec": 0.20,
            "tf_pending_queue_size": 20,
            "landing_target_publish_enabled": False,
            "landing_target_topic": "/mavros/landing_target/raw",
            "landing_target_num": 0,
            "landing_target_frame": 12,
            "safety_max_measurement_age_sec": 0.15,
            "safety_max_flow_anchor_age_sec": 0.20,
            "max_images_per_cycle": 3,
            "target_tracking_enabled": True,
            "target_track_alpha": 0.65,
            "target_track_beta": 0.12,
            "target_track_max_innovation_m": 1.0,
            "target_track_max_gap_sec": 0.50,
            "target_track_loss_timeout_sec": 0.35,
            "target_track_pose_topic": "/simtofly/target_tracking/pose",
            "target_track_velocity_topic": "/simtofly/target_tracking/velocity",
            "target_track_status_topic": "/simtofly/target_tracking/status",
            "landing_guidance_topic": "/simtofly/landing_guidance",
            "guidance_update_period_sec": 0.02,
            "guidance_max_measurement_age_sec": 0.15,
            "guidance_future_stamp_tolerance_sec": 0.03,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        p = lambda name: self.get_parameter(name).value
        self.timestamp_manager = TimestampManager(float(p("max_image_age_sec")), float(p("future_stamp_tolerance_sec")))
        self.synchronizer = SensorSynchronizer(float(p("camera_info_max_delta_sec")), int(p("image_queue_size")), int(p("camera_info_queue_size")))
        self.gimbal_manager = GimbalStateManager(list(p("gimbal_joint_names")), float(p("gimbal_max_bracket_sec")), float(p("gimbal_history_sec")), int(p("gimbal_max_samples")))
        self.clock_monitor = ClockMonitor()
        self.bridge = CvBridge()
        self.tracker = ArucoFlowTracker()
        self.tracker.set_optical_flow_enabled(bool(p("use_optical_flow")))
        from .aruco_flow_tracker import SafetyConfig
        self.safety_manager = SafetyStateManager(SafetyConfig(
            max_measurement_age_sec=float(p("safety_max_measurement_age_sec")),
            max_flow_anchor_age_sec=float(p("safety_max_flow_anchor_age_sec")),
            allow_flow_descent=False,
        ))
        self.target_tracker = TargetTracker(
            alpha=float(p("target_track_alpha")),
            beta=float(p("target_track_beta")),
            max_innovation_m=float(p("target_track_max_innovation_m")),
            max_track_gap_sec=float(p("target_track_max_gap_sec")),
            loss_timeout_sec=float(p("target_track_loss_timeout_sec")),
        )
        self.target_tracking_enabled = bool(p("target_tracking_enabled"))
        self.target_track_pose_pub = self.create_publisher(
            PoseStamped, str(p("target_track_pose_topic")), 10)
        self.target_track_velocity_pub = self.create_publisher(
            TwistStamped, str(p("target_track_velocity_topic")), 10)
        self.target_track_status_pub = self.create_publisher(
            String, str(p("target_track_status_topic")), 10)
        self.landing_guidance_pub = self.create_publisher(
            LandingGuidance, str(p("landing_guidance_topic")), 10)
        self.pose_estimator = ArucoPoseEstimator(
            marker_length_m=float(p("marker_length_m")),
            max_reprojection_error_px=float(p("max_reprojection_error_px")),
            min_distance_m=float(p("min_marker_distance_m")),
            max_distance_m=float(p("max_marker_distance_m")),
        )
        self.camera_optical_frame = str(p("camera_optical_frame"))
        self.target_frame = str(p("target_frame"))
        # Pass this node so tf2_ros can register its ROS-clock jump callback.
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_wait_timeout_ns = int(float(p("tf_wait_timeout_sec")) * 1e9)
        pending_size = int(p("tf_pending_queue_size"))
        self.max_images_per_cycle = int(p("max_images_per_cycle"))
        if pending_size < 1 or self.max_images_per_cycle < 1:
            raise ValueError("tf_pending_queue_size and max_images_per_cycle must be positive")
        self.tf_pending_queue = deque(maxlen=pending_size)
        self.landing_target_publish_enabled = bool(p("landing_target_publish_enabled"))
        if self.landing_target_publish_enabled:
            raise ValueError("LandingTarget publication is intentionally disabled until MAVLink frame semantics and vehicle response are validated.")
        # Visualization observations are cached by synchronizer sequence.
        # They are generated once per accepted Image, independently of CameraInfo.
        self._observations_by_sequence = {}
        self._debug_publish_warning_emitted = False
        self.stats = {k: 0 for k in (
            "images_received", "camera_info_received", "debug_images_published",
            "debug_image_failures", "valid_pairs", "stale_images",
            "future_images", "rejected_pairs", "gimbal_valid", "gimbal_missing",
            "clock_resets", "aruco_detections", "optical_flow_tracks", "tracking_lost",
            "tracking_invalid", "tracking_degraded", "tracking_valid", "pnp_valid",
            "pnp_rejected", "tf_valid", "tf_failed", "tf_expired", "tf_queue_dropped",
            "target_track_updates", "target_track_outliers", "target_track_rejected_time",
            "landing_targets_published")}
        self.image_sub = self.create_subscription(Image, p("image_topic"), self.on_image, qos_profile_sensor_data)
        self.info_sub = self.create_subscription(CameraInfo, p("camera_info_topic"), self.on_camera_info, qos_profile_sensor_data)
        self.debug_image_pub = self.create_publisher(
            Image, str(p("debug_image_topic")), qos_profile_sensor_data)
        self.gimbal_sub = self.create_subscription(JointState, p("gimbal_joint_states_topic"), self.on_gimbal, qos_profile_sensor_data)
        self.clock_sub = self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.processing_timer = self.create_timer(0.01, self.process_pending)
        self.diagnostics_timer = self.create_timer(float(p("diagnostics_period_sec")), self.report_diagnostics)
        self.guidance_timer = self.create_timer(
            float(p("guidance_update_period_sec")), self.publish_landing_guidance)
        self.add_on_set_parameters_callback(self.on_parameters_changed)
        self.get_logger().info("Precision landing perception initialized; LandingTarget publication remains disabled.")

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def on_clock(self, msg):
        clock_ns = stamp_to_ns(msg.clock)
        reset, reason = self.clock_monitor.update(clock_ns)
        if reset:
            self.synchronizer.clear()
            self.gimbal_manager.clear()
            self.tracker.reset(reason)
            self.target_tracker.reset()
            self.tf_pending_queue.clear()
            self._observations_by_sequence.clear()
            # Buffer(node=self) handles backward ROS-clock jumps internally.
            # Do not call Buffer.clear() here: it can also erase static TF data.
            self.stats["clock_resets"] += 1
            self.get_logger().warning(f"Simulation clock reset ({reason}); sensor and TF histories cleared.")

    def on_parameters_changed(self, parameters):
        for item in parameters:
            if item.name != "use_optical_flow":
                return SetParametersResult(successful=False, reason=f"Runtime change not supported: {item.name}")
            if item.type_ != Parameter.Type.BOOL:
                return SetParametersResult(successful=False, reason="use_optical_flow must be boolean")
        for item in parameters:
            if item.name == "use_optical_flow":
                self.tracker.set_optical_flow_enabled(item.value)
        return SetParametersResult(successful=True)

    def on_image(self, msg):
        """Run visualization/tracking once per accepted Image, without CameraInfo gating."""
        self.stats["images_received"] += 1
        if msg.header.frame_id != self.get_parameter("expected_image_frame_id").value:
            self.stats["rejected_pairs"] += 1
            return

        stamp_ns = stamp_to_ns(msg.header.stamp)
        check = self.timestamp_manager.validate(stamp_ns, self.now_ns())
        if not check.valid:
            if check.reason == "stale_stamp":
                self.stats["stale_images"] += 1
            elif check.reason == "future_stamp":
                self.stats["future_images"] += 1
            return

        observation = None
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            observation = self.tracker.process(frame, stamp_ns)
            decision = self.safety_manager.evaluate(observation, self.now_ns())
            self._record_tracking_observation(observation)
            if bool(self.get_parameter("publish_debug_image").value):
                self.publish_annotated_image(msg, frame, observation, decision)
        except Exception as exc:
            self.stats["tracking_invalid"] += 1
            self.get_logger().error(f"Image perception failed: {exc}")

        dropped = self.synchronizer.add_image(msg, time.monotonic_ns())
        if dropped is not None:
            self._observations_by_sequence.pop(dropped.sequence, None)
            self.stats["rejected_pairs"] += 1

        sequence = self.synchronizer.last_added_sequence
        if observation is not None:
            self._observations_by_sequence[sequence] = observation
        # The synchronizer queue is bounded; mirror that bound defensively.
        max_cached = int(self.get_parameter("image_queue_size").value)
        while len(self._observations_by_sequence) > max_cached:
            oldest_sequence = min(self._observations_by_sequence)
            self._observations_by_sequence.pop(oldest_sequence, None)

    def _record_tracking_observation(self, observation):
        if observation.valid:
            if observation.source == TrackingSource.ARUCO:
                self.stats["aruco_detections"] += 1
            elif observation.source == TrackingSource.OPTICAL_FLOW:
                self.stats["optical_flow_tracks"] += 1
        else:
            self.stats["tracking_lost"] += 1

    def publish_annotated_image(self, image_msg, frame, observation, decision):
        """Publish a display-only image; this output never authorizes PnP or TF."""
        try:
            annotated = frame.copy()
            if observation.valid and observation.corners is not None:
                points = np.asarray(observation.corners, dtype=np.int32).reshape(4, 2)
                color = (0, 255, 0) if observation.source == TrackingSource.ARUCO else (255, 180, 0)
                cv2.polylines(annotated, [points.reshape(-1, 1, 2)], True, color, 2)
                for point in points:
                    cv2.circle(annotated, tuple(point), 4, color, -1)
                label = f"{observation.source.value.upper()} id={observation.marker_id} q={observation.quality:.2f}"
            else:
                label = "ARUCO NOT DETECTED"

            state = decision.state.value.upper()
            cv2.putText(annotated, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.62, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(annotated, f"SAFETY: {state}", (12, 55),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 0) if state == "VALID" else (0, 165, 255),
                        2, cv2.LINE_AA)
            stamp_sec = stamp_to_ns(image_msg.header.stamp) / 1e9
            cv2.putText(annotated, f"t={stamp_sec:.6f}s", (12, 82),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)
            reason = decision.reason or observation.reason
            if reason:
                cv2.putText(annotated, reason[:90], (12, annotated.shape[0] - 14),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 200, 255), 1, cv2.LINE_AA)

            # Construct the ROS Image directly. This avoids CvBridge's
            # NumPy/OpenCV dtype mapping issue in the SIMTOFLY environment.
            debug_msg = Image()
            debug_msg.header = image_msg.header
            debug_msg.height, debug_msg.width = annotated.shape[:2]
            debug_msg.encoding = "bgr8"
            debug_msg.is_bigendian = 0
            debug_msg.step = int(debug_msg.width * 3)
            debug_msg.data = np.ascontiguousarray(annotated).tobytes()
            self.debug_image_pub.publish(debug_msg)
            self.stats["debug_images_published"] += 1
        except Exception as exc:
            self.stats["debug_image_failures"] += 1
            if not self._debug_publish_warning_emitted:
                self.get_logger().warning(f"Annotated image publication failed: {exc}")
                self._debug_publish_warning_emitted = True

    def on_camera_info(self, msg):
        self.stats["camera_info_received"] += 1
        self.synchronizer.add_camera_info(msg)

    def on_gimbal(self, msg):
        self.gimbal_manager.add_sample(stamp_to_ns(msg.header.stamp), msg.name, msg.position)

    def validate_camera_info(self, image, info):
        if image.header.frame_id != info.header.frame_id:
            return False, "frame_id_mismatch"
        if image.width != info.width or image.height != info.height:
            return False, "image_dimensions_mismatch"
        if len(info.k) != 9 or not all(math.isfinite(float(v)) for v in info.k):
            return False, "invalid_camera_matrix"
        if info.k[0] <= 0 or info.k[4] <= 0 or abs(info.k[8]) < 1e-12:
            return False, "invalid_focal_length_or_homogeneous_term"
        if not all(math.isfinite(float(v)) for v in info.d):
            return False, "invalid_distortion"
        if info.distortion_model not in ("plumb_bob", "rational_polynomial", ""):
            return False, f"unsupported_distortion_model:{info.distortion_model}"
        return True, ""

    def process_pending(self):
        now_mono = time.monotonic_ns()
        timeout_ns = int(float(self.get_parameter("unmatched_image_timeout_sec").value) * 1e9)
        processed = 0
        while processed < self.max_images_per_cycle and self.synchronizer.images:
            pair = self.synchronizer.pop_pair()
            if pair is None:
                oldest = self.synchronizer.oldest_image()
                if oldest and now_mono - oldest.arrival_monotonic_ns > timeout_ns:
                    dropped = self.synchronizer.drop_oldest_image()
                    if dropped is not None:
                        self._observations_by_sequence.pop(dropped.sequence, None)
                    self.stats["rejected_pairs"] += 1
                    continue
                break
            processed += 1
            image, info = pair.image, pair.camera_info
            observation = self._observations_by_sequence.pop(pair.sequence, None)
            valid, reason = self.validate_camera_info(image, info)
            if not valid:
                self.stats["rejected_pairs"] += 1
                self.get_logger().debug(f"CameraInfo rejected: {reason}")
                continue
            stamp_ns = get_stamp_ns(image)
            check = self.timestamp_manager.validate(stamp_ns, self.now_ns())
            if not check.valid:
                self.stats["stale_images" if check.reason == "stale_stamp" else "future_images"] += int(check.reason in ("stale_stamp", "future_stamp"))
                continue
            age = (self.now_ns() - stamp_ns) / 1e9
            if age > self.safety_manager.config.max_measurement_age_sec:
                self.stats["stale_images"] += 1
                continue
            self.stats["valid_pairs"] += 1
            gimbal = self.gimbal_manager.interpolate(stamp_ns)
            self.stats["gimbal_valid" if gimbal.valid else "gimbal_missing"] += 1
            if observation is None:
                self.stats["tracking_invalid"] += 1
                self.get_logger().debug(
                    f"No cached perception result for image sequence={pair.sequence}; PnP skipped.")
                continue

            # Re-evaluate freshness at measurement time. The image may have been
            # visualized promptly but become too old while waiting for CameraInfo.
            decision = self.safety_manager.evaluate(observation, self.now_ns())
            if decision.state == SafetyState.VALID:
                self.stats["tracking_valid"] += 1
            elif decision.state == SafetyState.DEGRADED:
                self.stats["tracking_degraded"] += 1
            elif decision.state in (SafetyState.INVALID, SafetyState.LOST):
                self.stats["tracking_invalid"] += 1

            # Strict source gate: only a fresh, actual ArUco detection can create PnP/TF work.
            if (observation.source == TrackingSource.ARUCO and observation.valid
                    and decision.state == SafetyState.VALID):
                self.create_pnp_pending(observation, info, stamp_ns, image.header.stamp)

        self.process_tf_pending()

    def create_pnp_pending(self, observation, info, stamp_ns, stamp_msg):
        K = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(info.d, dtype=np.float64)
        estimate = self.pose_estimator.estimate(observation.corners, K, D)
        if not estimate.valid:
            self.stats["pnp_rejected"] += 1
            self.get_logger().debug(f"PnP rejected: {estimate.reason}")
            return
        self.stats["pnp_valid"] += 1
        item = {
            "stamp_ns": int(stamp_ns),
            "stamp": stamp_msg,
            "arrival_monotonic_ns": time.monotonic_ns(),
            "position": tuple(float(v) for v in estimate.tvec.reshape(3)),
            "reprojection_error_px": float(estimate.reprojection_error_px),
        }
        if len(self.tf_pending_queue) == self.tf_pending_queue.maxlen:
            self.tf_pending_queue.popleft()
            self.stats["tf_queue_dropped"] += 1
        self.tf_pending_queue.append(item)

    def process_tf_pending(self):
        if not self.tf_pending_queue:
            return
        now_ros = self.now_ns()
        now_mono = time.monotonic_ns()
        count = len(self.tf_pending_queue)
        for _ in range(count):
            item = self.tf_pending_queue.popleft()
            age_sec = (now_ros - item["stamp_ns"]) / 1e9
            if age_sec < -self.timestamp_manager.future_tolerance_ns / 1e9 or age_sec > self.safety_manager.config.max_measurement_age_sec:
                self.stats["tf_expired"] += 1
                continue
            waited = now_mono - item["arrival_monotonic_ns"]
            if waited > self.tf_wait_timeout_ns:
                self.stats["tf_expired"] += 1
                continue
            pose = PoseStamped()
            pose.header.stamp = item["stamp"]
            pose.header.frame_id = self.camera_optical_frame
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = item["position"]
            pose.pose.orientation.w = 1.0
            try:
                image_time = Time(nanoseconds=item["stamp_ns"], clock_type=self.get_clock().clock_type)
                transform = self.tf_buffer.lookup_transform(
                    self.target_frame, self.camera_optical_frame, image_time,
                    timeout=Duration(nanoseconds=0))
                transformed = do_transform_pose(pose.pose, transform)
            except TransformException as exc:
                # Retry only while the independent wall-clock TF wait budget remains.
                if waited <= self.tf_wait_timeout_ns:
                    self.tf_pending_queue.append(item)
                else:
                    self.stats["tf_failed"] += 1
                    self.get_logger().debug(f"TF lookup failed at image time: {exc}")
                continue
            position = (float(transformed.position.x), float(transformed.position.y), float(transformed.position.z))
            if not all(math.isfinite(v) for v in position):
                self.stats["tf_failed"] += 1
                continue
            # Re-check age immediately before accepting transformed result.
            final_age = (self.now_ns() - item["stamp_ns"]) / 1e9
            if final_age < -0.03 or final_age > self.safety_manager.config.max_measurement_age_sec:
                self.stats["tf_expired"] += 1
                continue
            self.stats["tf_valid"] += 1
            if self.target_tracking_enabled:
                estimate = self.target_tracker.update(position, item["stamp_ns"])
                if estimate is None:
                    self.stats["target_track_rejected_time"] += 1
                elif estimate.measurement_accepted:
                    self.stats["target_track_updates"] += 1
                    self.publish_target_track(estimate)
                else:
                    self.stats["target_track_outliers"] += 1
                self.publish_target_track_status()
            self.get_logger().debug(
                f"TARGET {self.target_frame} stamp={item['stamp_ns']/1e9:.6f}s "
                f"x={position[0]:.3f} y={position[1]:.3f} z={position[2]:.3f} "
                f"reproj={item['reprojection_error_px']:.2f}px")
            # Deliberately do not publish MAVROS messages in this validated perception stage.

    def publish_target_track(self, estimate):
        """Publish filtered state at the accepted measurement timestamp."""
        pose = PoseStamped()
        pose.header.stamp.sec = int(estimate.stamp_ns // 1_000_000_000)
        pose.header.stamp.nanosec = int(estimate.stamp_ns % 1_000_000_000)
        pose.header.frame_id = self.target_frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = estimate.position
        pose.pose.orientation.w = 1.0
        self.target_track_pose_pub.publish(pose)

        velocity = TwistStamped()
        velocity.header = pose.header
        (velocity.twist.linear.x, velocity.twist.linear.y,
         velocity.twist.linear.z) = estimate.velocity
        self.target_track_velocity_pub.publish(velocity)

    def publish_target_track_status(self):
        msg = String()
        msg.data = self.target_tracker.status.value
        self.target_track_status_pub.publish(msg)

    def publish_landing_guidance(self):
        """Publish one atomic, freshness-checked guidance sample at a fixed rate."""
        from .landing_guidance_interface import evaluate_guidance, status_to_code

        now_ns = self.now_ns()
        estimate = self.target_tracker.check_timeout(now_ns) if self.target_tracking_enabled else None
        snapshot = evaluate_guidance(
            estimate=estimate,
            status=self.target_tracker.status,
            now_ns=now_ns,
            frame_id=self.target_frame,
            max_age_sec=float(self.get_parameter("guidance_max_measurement_age_sec").value),
            future_tolerance_sec=float(self.get_parameter("guidance_future_stamp_tolerance_sec").value),
            enabled=self.target_tracking_enabled,
        )
        msg = LandingGuidance()
        if snapshot.measurement_stamp_ns > 0:
            msg.header.stamp.sec = int(snapshot.measurement_stamp_ns // 1_000_000_000)
            msg.header.stamp.nanosec = int(snapshot.measurement_stamp_ns % 1_000_000_000)
        msg.header.frame_id = snapshot.frame_id
        msg.valid = snapshot.valid
        msg.tracking_status = status_to_code(snapshot.tracking_status)
        msg.measurement_age_sec = float(snapshot.measurement_age_sec)
        msg.target_position.x, msg.target_position.y, msg.target_position.z = snapshot.position
        msg.target_velocity.x, msg.target_velocity.y, msg.target_velocity.z = snapshot.velocity
        msg.rejection_reason = snapshot.rejection_reason
        self.landing_guidance_pub.publish(msg)
        self.publish_target_track_status()

    def report_diagnostics(self):
        queue_text = (f"image_q={len(self.synchronizer.images)} "
                      f"camera_info_q={len(self.synchronizer.camera_infos)} "
                      f"tf_pending_q={len(self.tf_pending_queue)}")
        stats = " ".join(f"{k}={v}" for k, v in self.stats.items())
        self.get_logger().info(f"SYNC/PERCEPTION {stats} {queue_text}")


def main(args=None):
    rclpy.init(args=args)
    node = PrecisionLandingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
