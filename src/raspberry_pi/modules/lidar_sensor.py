"""RPLidar A1M8 360-degree 2D LiDAR sensor interface for SLAM and obstacle detection."""

from __future__ import annotations

import logging
import math
import threading
from typing import Any, Optional

try:
    from rplidar import RPLidar, RPLidarException
except ImportError:  # pragma: no cover - optional hardware dependency
    RPLidar = None  # type: ignore[assignment, misc]

    class RPLidarException(Exception):
        """Fallback exception when rplidar package is unavailable."""


logger = logging.getLogger(__name__)


class LidarSensor:
    """Thread-safe wrapper around Slamtec RPLidar A1M8 for 360-degree scanning and SLAM."""

    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 115200, timeout: float = 3.0) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._lidar: Optional[Any] = None
        self._lock = threading.RLock()
        self._scan_data: dict[int, float] = {}
        self._running = False
        self._thread: Optional[threading.Thread] = None

    def connect(self) -> bool:
        """Open connection to the RPLidar unit and verify device health."""
        if RPLidar is None:
            logger.error("rplidar library is not installed; cannot connect to %s", self.port)
            return False
        try:
            self._lidar = RPLidar(self.port, baudrate=self.baudrate, timeout=self.timeout)
            health = self._lidar.get_health()
            logger.info("Connected to RPLidar on %s (health=%s)", self.port, health)
            return True
        except (RPLidarException, OSError) as exc:
            logger.exception("Failed to connect to RPLidar on %s: %s", self.port, exc)
            self._lidar = None
            return False

    def disconnect(self) -> None:
        """Stop background scanning and safely shut down the LiDAR motor."""
        self.stop()
        if self._lidar is not None:
            try:
                self._lidar.stop()
                self._lidar.stop_motor()
                self._lidar.disconnect()
            except (RPLidarException, OSError) as exc:
                logger.warning("Error during RPLidar disconnect: %s", exc)
            finally:
                self._lidar = None

    def start(self) -> bool:
        """Start background 360-degree scan acquisition thread."""
        if self._running:
            return True
        if self._lidar is None and not self.connect():
            return False
        self._running = True
        self._thread = threading.Thread(target=self._scan_loop, name="LidarScanThread", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        """Signal the scan thread to stop and wait for clean termination."""
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None

    def _scan_loop(self) -> None:
        """Continuously ingest full 360-degree scans into the thread-safe buffer."""
        assert self._lidar is not None
        try:
            for scan in self._lidar.iter_scans(max_buf_meas=1000):
                if not self._running:
                    break
                frame = {
                    int(round(ang)) % 360: dist_mm / 1000.0
                    for qual, ang, dist_mm in scan
                    if qual > 0 and dist_mm > 0
                }
                with self._lock:
                    self._scan_data = frame
        except (RPLidarException, OSError) as exc:
            logger.error("RPLidar scan loop aborted: %s", exc)
            self._running = False

    def process_scan(
        self, scan_rays: list[dict[str, float]], front_threshold_m: float = 1.2
    ) -> dict[str, Any]:
        """Filter invalid rays, update thread-safe scan map, and compute front clearance."""
        valid = [r for r in scan_rays if r.get("quality", 0) > 0 and r.get("distance_m", 0.0) > 0.0]
        with self._lock:
            self._scan_data = {int(round(r["angle_deg"])) % 360: float(r["distance_m"]) for r in valid}
        if not valid:
            return {"valid_rays": 0, "min_distance_m": float("inf"), "front_blocked": False}
        min_dist = min(float(r["distance_m"]) for r in valid)
        front_rays = [
            float(r["distance_m"]) for r in valid if (r["angle_deg"] <= 30.0 or r["angle_deg"] >= 330.0)
        ]
        front_min = min(front_rays) if front_rays else min_dist
        return {"valid_rays": len(valid), "min_distance_m": min_dist, "front_blocked": front_min < front_threshold_m}

    def get_latest_scan(self) -> dict[int, float]:
        """Return a thread-safe copy of the latest angle (deg) -> distance (m) scan."""
        with self._lock:
            return dict(self._scan_data)

    def detect_obstacles(
        self, min_dist: float = 0.15, max_dist: float = 1.5, sector: Optional[tuple[int, int]] = None
    ) -> list[tuple[int, float]]:
        """Return sorted (angle_deg, distance_m) obstacles within range and optional sector."""
        obstacles: list[tuple[int, float]] = []
        for angle, dist in self.get_latest_scan().items():
            if not (min_dist <= dist <= max_dist):
                continue
            if sector is not None:
                start, end = sector[0] % 360, sector[1] % 360
                in_sec = start <= angle <= end if start <= end else (angle >= start or angle <= end)
                if not in_sec:
                    continue
            obstacles.append((angle, dist))
        return sorted(obstacles, key=lambda item: item[1])

    def to_slam_rays(self, num_rays: int = 360, max_range_m: float = 12.0) -> list[float]:
        """Convert latest scan into fixed-size ray distances in meters for 2D SLAM."""
        scan = self.get_latest_scan()
        step = 360.0 / num_rays
        return [min(scan.get(int(round(i * step)) % 360, max_range_m), max_range_m) for i in range(num_rays)]

    def get_cartesian_points(self, pose: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> list[tuple[float, float]]:
        """Transform latest scan into world-frame 2D (x, y) coordinates given robot pose."""
        rx, ry, ryaw = pose
        return [
            (rx + dist * math.cos(math.radians(ang) + ryaw), ry + dist * math.sin(math.radians(ang) + ryaw))
            for ang, dist in self.get_latest_scan().items()
        ]


LidarProcessor = LidarSensor
