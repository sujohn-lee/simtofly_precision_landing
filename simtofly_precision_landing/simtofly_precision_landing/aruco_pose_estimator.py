from dataclasses import dataclass
import cv2
import numpy as np


@dataclass
class PoseEstimate:
    valid: bool
    rvec: np.ndarray = None
    tvec: np.ndarray = None
    reprojection_error_px: float = float("inf")
    reason: str = ""


class ArucoPoseEstimator:
    def __init__(self, marker_length_m=0.50, max_reprojection_error_px=3.0,
                 min_distance_m=0.05, max_distance_m=30.0):
        if marker_length_m <= 0 or min_distance_m < 0 or max_distance_m <= min_distance_m:
            raise ValueError("invalid marker or distance configuration")
        if max_reprojection_error_px <= 0:
            raise ValueError("max_reprojection_error_px must be positive")
        self.marker_length_m = float(marker_length_m)
        self.max_reprojection_error_px = float(max_reprojection_error_px)
        self.min_distance_m = float(min_distance_m)
        self.max_distance_m = float(max_distance_m)
        h = self.marker_length_m / 2.0
        self.object_points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)

    def estimate(self, corners, camera_matrix, distortion):
        try:
            image_points = np.asarray(corners, dtype=np.float32).reshape(4, 2)
            K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
            D = np.asarray(distortion, dtype=np.float64).reshape(-1)
            if not np.all(np.isfinite(image_points)):
                return PoseEstimate(False, reason="invalid_corners")
            if not np.all(np.isfinite(K)) or K[0, 0] <= 0 or K[1, 1] <= 0 or abs(K[2, 2]) < 1e-12:
                return PoseEstimate(False, reason="invalid_camera_matrix")
            if not np.all(np.isfinite(D)):
                return PoseEstimate(False, reason="invalid_distortion")
            result = cv2.solvePnPGeneric(self.object_points, image_points, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            success, rvecs, tvecs = result[:3]
            if not success or len(rvecs) == 0:
                return PoseEstimate(False, reason="pnp_failed")
            candidates = []
            for rvec, tvec in zip(rvecs, tvecs):
                rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
                tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)
                if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
                    continue
                distance = float(np.linalg.norm(tvec))
                if tvec[2, 0] <= 0 or not self.min_distance_m <= distance <= self.max_distance_m:
                    continue
                projected, _ = cv2.projectPoints(self.object_points, rvec, tvec, K, D)
                error = float(np.mean(np.linalg.norm(projected.reshape(4, 2) - image_points, axis=1)))
                if np.isfinite(error):
                    candidates.append((error, rvec, tvec))
            if not candidates:
                return PoseEstimate(False, reason="no_valid_pnp_solution")
            error, rvec, tvec = min(candidates, key=lambda item: item[0])
            if error > self.max_reprojection_error_px:
                return PoseEstimate(False, reprojection_error_px=error, reason="reprojection_error_too_high")
            return PoseEstimate(True, rvec, tvec, error, "ok")
        except (ValueError, TypeError, cv2.error) as exc:
            return PoseEstimate(False, reason=f"pnp_exception:{exc}")
