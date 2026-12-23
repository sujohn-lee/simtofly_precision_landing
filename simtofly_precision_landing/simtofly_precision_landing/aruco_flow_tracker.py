from __future__ import annotations
from dataclasses import dataclass
from enum import Enum
from typing import Optional
import cv2
import numpy as np


class TrackingSource(str, Enum):
    ARUCO = "aruco"
    OPTICAL_FLOW = "optical_flow"
    NONE = "none"


class SafetyState(str, Enum):
    VALID = "valid"
    DEGRADED = "degraded"
    INVALID = "invalid"
    LOST = "lost"


@dataclass(frozen=True)
class TrackerConfig:
    dictionary_name: str = "DICT_4X4_50"
    target_id: Optional[int] = 0
    min_marker_area_px: float = 100.0
    min_quad_area_px: float = 80.0
    min_edge_length_px: float = 4.0
    min_area_ratio: float = 0.45
    max_area_ratio: float = 2.20
    max_frame_gap_sec: float = 0.20
    max_flow_anchor_age_sec: float = 0.35
    max_flow_forward_backward_error_px: float = 1.5
    max_flow_corner_error_px: float = 2.5
    lk_win_size: int = 21
    lk_max_level: int = 3
    lk_max_iterations: int = 30
    lk_epsilon: float = 0.01


@dataclass(frozen=True)
class TrackingObservation:
    stamp_ns: int
    source: TrackingSource
    marker_id: Optional[int]
    corners: Optional[np.ndarray]
    quality: float
    valid: bool
    aruco_anchor_stamp_ns: Optional[int]
    reason: str = ""

    @staticmethod
    def invalid(stamp_ns, reason):
        return TrackingObservation(int(stamp_ns), TrackingSource.NONE, None, None, 0.0, False, None, reason)


@dataclass(frozen=True)
class SafetyDecision:
    state: SafetyState
    observation_valid: bool
    coordinates_usable: bool
    descent_permitted: bool
    measurement_age_sec: float
    aruco_anchor_age_sec: float
    reason: str


@dataclass(frozen=True)
class SafetyConfig:
    max_measurement_age_sec: float = 0.15
    max_future_stamp_sec: float = 0.03
    max_flow_anchor_age_sec: float = 0.20
    min_aruco_quality: float = 0.05
    min_flow_quality: float = 0.35
    allow_flow_descent: bool = False


class ArucoFlowTracker:
    def __init__(self, config=TrackerConfig()):
        self.config = config
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("OpenCV ArUco module unavailable; install opencv-contrib-python or ROS OpenCV contrib")
        if not hasattr(cv2.aruco, config.dictionary_name):
            raise ValueError(f"Unknown ArUco dictionary: {config.dictionary_name}")
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config.dictionary_name))
        params = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, "DetectorParameters") else cv2.aruco.DetectorParameters_create()
        self.params = params
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params) if hasattr(cv2.aruco, "ArucoDetector") else None
        self.enabled = True
        self.reset()

    def reset(self, reason="reset"):
        self.prev_gray = None
        self.prev_corners = None
        self.last_aruco_ns = None
        self.last_stamp_ns = None
        self.last_marker_id = None

    def set_optical_flow_enabled(self, enabled):
        enabled = bool(enabled)
        if enabled != self.enabled:
            self.enabled = enabled
            self.reset("mode_changed")

    @staticmethod
    def _gray(image):
        if not isinstance(image, np.ndarray) or image.size == 0:
            raise ValueError("empty_or_invalid_image")
        if image.ndim == 2:
            gray = image
        elif image.ndim == 3 and image.shape[2] == 3:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        elif image.ndim == 3 and image.shape[2] == 4:
            gray = cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
        else:
            raise ValueError("unsupported_image_shape")
        return np.ascontiguousarray(gray if gray.dtype == np.uint8 else np.clip(gray, 0, 255).astype(np.uint8))

    @staticmethod
    def _area(points):
        return float(abs(cv2.contourArea(np.asarray(points, dtype=np.float32))))

    def _valid_quad(self, points, reference=None):
        p = np.asarray(points, dtype=np.float32).reshape(4, 2)
        if not np.all(np.isfinite(p)) or self._area(p) < self.config.min_quad_area_px:
            return False, 0.0
        if not cv2.isContourConvex(p.reshape(-1, 1, 2)):
            return False, 0.0
        edges = np.linalg.norm(np.roll(p, -1, axis=0) - p, axis=1)
        if float(edges.min()) < self.config.min_edge_length_px:
            return False, 0.0
        area = self._area(p)
        if reference is not None:
            old = self._area(reference)
            ratio = area / max(old, 1e-9)
            if not self.config.min_area_ratio <= ratio <= self.config.max_area_ratio:
                return False, 0.0
        return True, area

    def _detect(self, gray):
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        if ids is None:
            return None
        found = []
        for i, raw_id in enumerate(np.asarray(ids).reshape(-1)):
            marker_id = int(raw_id)
            if self.config.target_id is not None and marker_id != self.config.target_id:
                continue
            points = np.asarray(corners[i], dtype=np.float32).reshape(4, 2)
            valid, area = self._valid_quad(points)
            if valid and area >= self.config.min_marker_area_px:
                found.append((area, marker_id, points))
        if not found:
            return None
        area, marker_id, points = max(found, key=lambda x: x[0])
        return marker_id, points.copy(), float(np.clip(area / (area + 500.0), 0.0, 1.0))

    def _flow(self, gray, stamp_ns):
        if self.prev_gray is None or self.prev_corners is None or self.last_aruco_ns is None or self.last_stamp_ns is None:
            return None
        anchor_age = (stamp_ns - self.last_aruco_ns) / 1e9
        frame_gap = (stamp_ns - self.last_stamp_ns) / 1e9
        if not 0 <= anchor_age <= self.config.max_flow_anchor_age_sec or not 0 < frame_gap <= self.config.max_frame_gap_sec:
            return None
        p0 = self.prev_corners.reshape(-1, 1, 2).astype(np.float32)
        lk = dict(winSize=(self.config.lk_win_size, self.config.lk_win_size), maxLevel=self.config.lk_max_level,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, self.config.lk_max_iterations, self.config.lk_epsilon))
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, p0, None, **lk)
        if p1 is None or st1 is None or not np.all(st1.reshape(-1) == 1):
            return None
        back, st2, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev_gray, p1, None, **lk)
        if back is None or st2 is None or not np.all(st2.reshape(-1) == 1):
            return None
        fb = float(np.mean(np.linalg.norm(p0.reshape(4, 2) - back.reshape(4, 2), axis=1)))
        if not np.isfinite(fb) or fb > self.config.max_flow_forward_backward_error_px:
            return None
        points = p1.reshape(4, 2)
        motion = np.linalg.norm(points - p0.reshape(4, 2), axis=1)
        if not np.all(np.isfinite(motion)) or float(motion.max()) > self.config.max_flow_corner_error_px * 20:
            return None
        valid, _ = self._valid_quad(points, self.prev_corners)
        if not valid:
            return None
        self.prev_gray, self.prev_corners = gray.copy(), points.copy()
        quality = float(np.clip(1.0 - fb / max(self.config.max_flow_forward_backward_error_px, 1e-6), 0, 1))
        return TrackingObservation(stamp_ns, TrackingSource.OPTICAL_FLOW, self.last_marker_id, points.copy(),
                                   quality, True, self.last_aruco_ns, "validated_optical_flow")

    def process(self, image, image_stamp_ns):
        stamp_ns = int(image_stamp_ns)
        if stamp_ns <= 0:
            return TrackingObservation.invalid(stamp_ns, "invalid_image_timestamp")
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            reason = "duplicate_image_timestamp" if stamp_ns == self.last_stamp_ns else "backward_time_jump"
            self.reset(reason)
            return TrackingObservation.invalid(stamp_ns, reason)
        try:
            gray = self._gray(image)
        except (ValueError, cv2.error) as exc:
            self.reset("invalid_image")
            self.last_stamp_ns = stamp_ns
            return TrackingObservation.invalid(stamp_ns, str(exc))
        try:
            detection = self._detect(gray)
        except cv2.error as exc:
            detection = None
            detect_error = f"aruco_detector_error:{exc}"
        else:
            detect_error = ""
        if detection is not None:
            marker_id, corners, quality = detection
            self.last_stamp_ns = stamp_ns
            self.last_aruco_ns = stamp_ns
            self.last_marker_id = marker_id
            if self.enabled:
                self.prev_gray, self.prev_corners = gray.copy(), corners.copy()
            else:
                self.prev_gray = self.prev_corners = None
            return TrackingObservation(stamp_ns, TrackingSource.ARUCO, marker_id, corners.copy(), quality, True, stamp_ns, "aruco_detected")
        flow = self._flow(gray, stamp_ns) if self.enabled else None
        self.last_stamp_ns = stamp_ns
        if flow is not None:
            return flow
        self.prev_gray = self.prev_corners = None
        return TrackingObservation.invalid(stamp_ns, detect_error or ("aruco_not_detected_optical_flow_disabled" if not self.enabled else "aruco_and_flow_unavailable"))


class SafetyStateManager:
    def __init__(self, config=SafetyConfig()):
        self.config = config
        self._last_decision = None

    def evaluate(self, observation, now_ros_ns):
        now = int(now_ros_ns)
        age = (now - observation.stamp_ns) / 1e9 if observation.stamp_ns > 0 else float("inf")
        anchor_age = ((now - observation.aruco_anchor_stamp_ns) / 1e9
                      if observation.aruco_anchor_stamp_ns is not None else float("inf"))
        def result(state, valid, usable, descent, reason):
            self._last_decision = SafetyDecision(state, valid, usable, descent, age, anchor_age, reason)
            return self._last_decision
        if now <= 0 or observation.stamp_ns <= 0:
            return result(SafetyState.INVALID, False, False, False, "invalid_clock_or_measurement_stamp")
        if age < -self.config.max_future_stamp_sec:
            return result(SafetyState.INVALID, False, False, False, "measurement_from_future")
        if age > self.config.max_measurement_age_sec:
            return result(SafetyState.LOST, False, False, False, "stale_measurement_rejected")
        if not observation.valid or observation.corners is None:
            return result(SafetyState.LOST, False, False, False, observation.reason or "no_current_observation")
        corners = np.asarray(observation.corners)
        if corners.shape != (4, 2) or not np.all(np.isfinite(corners)):
            return result(SafetyState.INVALID, False, False, False, "invalid_corner_payload")
        if observation.source == TrackingSource.ARUCO:
            if observation.quality < self.config.min_aruco_quality or observation.aruco_anchor_stamp_ns != observation.stamp_ns:
                return result(SafetyState.INVALID, False, False, False, "invalid_aruco_quality_or_anchor")
            return result(SafetyState.VALID, True, True, True, "fresh_aruco_observation")
        if observation.source == TrackingSource.OPTICAL_FLOW:
            if observation.quality < self.config.min_flow_quality:
                return result(SafetyState.INVALID, False, False, False, "flow_quality_below_threshold")
            if anchor_age < 0 or anchor_age > self.config.max_flow_anchor_age_sec:
                return result(SafetyState.LOST, False, False, False, "stale_aruco_flow_anchor")
            descent = bool(self.config.allow_flow_descent)
            return result(SafetyState.DEGRADED, True, True, descent, "flow_degraded_policy_enabled" if descent else "flow_only_descent_inhibited")
        return result(SafetyState.LOST, False, False, False, "unknown_tracking_source")

    @property
    def last_decision(self):
        return self._last_decision
