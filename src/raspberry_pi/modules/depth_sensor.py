"""Intel RealSense D435i RGB-D depth camera module for obstacle, pit, and point cloud perception."""

from __future__ import annotations

import logging
from typing import Any, Optional

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover - optional OpenCV dependency
    cv2 = None  # type: ignore[assignment]

try:
    import pyrealsense2 as rs
except ImportError:  # pragma: no cover - optional hardware dependency
    rs = None  # type: ignore[assignment]


logger = logging.getLogger(__name__)


class DepthSensor:
    """Wrapper for Intel RealSense D435i providing RGB-D capture, heatmaps, and pit detection."""

    def __init__(
        self, width: int = 640, height: int = 480, fps: int = 30, obstacle_threshold_m: float = 1.5
    ) -> None:
        self.width = width
        self.height = height
        self.fps = fps
        self.obstacle_threshold_m = obstacle_threshold_m
        self.depth_scale: float = 0.001
        self._pipeline: Optional[Any] = None
        self._align: Optional[Any] = None
        self._fx: float = 615.0
        self._fy: float = 615.0

    def start(self) -> bool:
        """Initialize and start the RealSense color and depth streams."""
        if rs is None:
            logger.error("pyrealsense2 is not installed; cannot start D435i stream")
            return False
        try:
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
            config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
            profile = pipeline.start(config)
            self.depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
            intr = profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
            self._fx, self._fy = float(intr.fx), float(intr.fy)
            self._align = rs.align(rs.stream.color)
            self._pipeline = pipeline
            logger.info("RealSense D435i started (%dx%d @ %dfps)", self.width, self.height, self.fps)
            return True
        except RuntimeError as exc:
            logger.exception("Failed to start RealSense D435i pipeline: %s", exc)
            self._pipeline = None
            return False

    def stop(self) -> None:
        """Stop the RealSense streaming pipeline safely."""
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except RuntimeError as exc:
                logger.warning("Error stopping RealSense pipeline: %s", exc)
            finally:
                self._pipeline = None

    def capture_frames(self, timeout_ms: int = 5000) -> tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Capture aligned BGR color image and depth map in meters."""
        if self._pipeline is None or self._align is None:
            logger.warning("DepthSensor.capture_frames called before start()")
            return None, None
        try:
            frames = self._align.process(self._pipeline.wait_for_frames(timeout_ms))
            depth_frame, color_frame = frames.get_depth_frame(), frames.get_color_frame()
            if not depth_frame or not color_frame:
                return None, None
            color_img = np.asanyarray(color_frame.get_data())
            depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * self.depth_scale
            return color_img, depth_m
        except RuntimeError as exc:
            logger.error("Frame capture error: %s", exc)
            return None, None

    def generate_depth_heatmap(self, depth_m: np.ndarray, max_range_m: float = 6.0) -> np.ndarray:
        """Convert a metric depth array into an 8-bit BGR false-color depth heatmap."""
        clipped = np.clip(np.nan_to_num(depth_m, nan=max_range_m), 0.0, max_range_m)
        normalized = ((1.0 - clipped / max_range_m) * 255.0).astype(np.uint8)
        if cv2 is not None:
            return cv2.applyColorMap(normalized, cv2.COLORMAP_INFERNO)
        rgb = np.zeros((*normalized.shape, 3), dtype=np.uint8)
        rgb[..., 2] = normalized
        rgb[..., 1] = (255 - np.abs(normalized.astype(np.int16) - 128) * 2).clip(0, 255).astype(np.uint8)
        rgb[..., 0] = 255 - normalized
        return rgb

    def calculate_obstacle_distance(
        self, depth_m: np.ndarray, roi: Optional[tuple[int, int, int, int]] = None
    ) -> float:
        """Compute robust near-obstacle distance (meters) from the 5th percentile valid depth."""
        h, w = depth_m.shape[:2]
        x1, y1, x2, y2 = roi if roi is not None else (w // 4, h // 4, 3 * w // 4, 3 * h // 4)
        patch = depth_m[y1:y2, x1:x2]
        valid = patch[(patch > 0.05) & np.isfinite(patch)]
        return float(np.percentile(valid, 5)) if valid.size > 0 else float("inf")

    def process_frame(self, depth_frame: Any) -> dict[str, Any]:
        """Process a 2D depth matrix (meters) for obstacle clearance and valid pixel ratio."""
        arr = np.asarray(depth_frame, dtype=np.float32)
        valid = arr[(arr > 0.0) & np.isfinite(arr)]
        valid_ratio = float(valid.size) / float(arr.size) if arr.size else 0.0
        min_dist = float(np.min(valid)) if valid.size else float("inf")
        return {
            "min_distance_m": min_dist,
            "obstacle_detected": min_dist < self.obstacle_threshold_m,
            "valid_ratio": valid_ratio,
        }

    def detect_floor_and_pits(
        self, depth_m: np.ndarray, expected_floor_m: float = 0.55, pit_threshold_m: float = 0.35
    ) -> dict[str, Any]:
        """Analyze lower frustum band to measure floor distance and flag flooded pits or drop-offs."""
        floor_band = depth_m[int(depth_m.shape[0] * 0.7) :, :]
        valid = floor_band[(floor_band > 0.05) & np.isfinite(floor_band)]
        if valid.size == 0:
            return {"floor_distance_m": None, "pit_detected": False, "drop_delta_m": 0.0}
        median_floor, p90_floor = float(np.median(valid)), float(np.percentile(valid, 90))
        drop_delta = max(0.0, p90_floor - expected_floor_m)
        pit_detected = drop_delta >= pit_threshold_m
        if pit_detected:
            logger.warning("Floor drop-off / pit detected (delta=%.2fm, p90=%.2fm)", drop_delta, p90_floor)
        return {
            "floor_distance_m": round(median_floor, 3),
            "pit_detected": pit_detected,
            "drop_delta_m": round(drop_delta, 3),
        }

    def generate_point_cloud(self, depth_m: np.ndarray, stride: int = 4, max_range_m: float = 8.0) -> np.ndarray:
        """Back-project valid depth pixels into an (N, 3) XYZ point cloud in meters."""
        sub = depth_m[::stride, ::stride]
        h, w = sub.shape
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        mask = (sub > 0.05) & (sub <= max_range_m) & np.isfinite(sub)
        z = sub[mask]
        x = (u[mask] - (w - 1) / 2.0) * stride * z / self._fx
        y = (v[mask] - (h - 1) / 2.0) * stride * z / self._fy
        return np.column_stack((x, y, z))


DepthProcessor = DepthSensor
