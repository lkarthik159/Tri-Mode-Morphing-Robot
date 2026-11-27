"""
Sensor Fusion — Integrates all Astra Quad perception sensors.

Data sources:
  • Ultrasonic (4× HC-SR04)  — via ESP32 serial bridge
  • RPLidar A1M8             — USB, 2-D 360° LIDAR
  • Intel RealSense D435i    — USB, RGB-D camera + IMU
  • TI IWR1443 mmWave radar  — USB/UART, 60 GHz point cloud
  • Gas sensors              — via ESP32 ADC (CH₄ / CO)

All sensor reads run in background threads; callers access a unified
:class:`SensorState` snapshot at any time.
"""
from __future__ import annotations

import enum
import logging
import math
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)

# ── Optional sensor libraries (graceful fallback) ───────────────────────────
try:
    from rplidar import RPLidar          # type: ignore[import-untyped]
    _HAS_RPLIDAR = True
except ImportError:
    _HAS_RPLIDAR = False
    logger.warning("rplidar library not available — LIDAR disabled")

try:
    import pyrealsense2 as rs            # type: ignore[import-untyped]
    _HAS_REALSENSE = True
except ImportError:
    _HAS_REALSENSE = False
    logger.warning("pyrealsense2 library not available — RealSense disabled")

try:
    import serial as _serial
    _HAS_SERIAL = True
except ImportError:
    _HAS_SERIAL = False


# ── Data types ──────────────────────────────────────────────────────────────

class TerrainType(enum.Enum):
    FLAT    = "flat"
    ROUGH   = "rough"
    PIT     = "pit"
    STAIRS  = "stairs"
    UNKNOWN = "unknown"


class GasHazard(enum.Enum):
    NONE     = "none"
    LOW      = "low"
    MODERATE = "moderate"
    HIGH     = "high"


@dataclass
class ObstaclePoint:
    """A single obstacle detection."""
    x: float       # mm in body frame
    y: float
    z: float = 0.0
    source: str = ""


@dataclass
class HumanDetection:
    """Detected person."""
    x: float       # metres from sensor
    y: float
    z: float
    confidence: float = 0.0
    source: str = ""


@dataclass
class SensorState:
    """Unified snapshot of all sensor data."""
    # Ultrasonics (cm)
    us_front: int = 0
    us_rear: int = 0
    us_left: int = 0
    us_right: int = 0
    # Battery
    battery_mv: int = 0
    # Gas
    gas_ch4: int = 0
    gas_co: int = 0
    gas_hazard: GasHazard = GasHazard.NONE
    # Terrain
    terrain: TerrainType = TerrainType.UNKNOWN
    # LIDAR
    lidar_points: list[tuple[float, float]] = field(default_factory=list)  # (angle_deg, dist_mm)
    # Obstacle map (body frame, mm)
    obstacles: list[ObstaclePoint] = field(default_factory=list)
    # Human detections
    humans: list[HumanDetection] = field(default_factory=list)
    # Depth frame stats
    depth_min_m: float = 0.0
    depth_mean_m: float = 0.0
    # mmWave radar points
    radar_points: list[tuple[float, float, float]] = field(default_factory=list)  # (x,y,z) metres
    # Timestamp
    timestamp: float = field(default_factory=time.monotonic)


# ── Thresholds ──────────────────────────────────────────────────────────────
GAS_CH4_LOW       = 500
GAS_CH4_MODERATE  = 1500
GAS_CH4_HIGH      = 3000
GAS_CO_LOW        = 50
GAS_CO_MODERATE   = 200
GAS_CO_HIGH       = 800

OBSTACLE_NEAR_CM  = 30
DEPTH_PIT_THRESH  = 1.5   # metres — sudden depth increase = pit


class SensorFusion:
    """Fuses data from all Astra Quad sensors into a :class:`SensorState`.

    Parameters
    ----------
    esp32_bridge : object
        Instance of :class:`ESP32SerialBridge` for ultrasonic / gas data.
    lidar_port : str
        Serial port for RPLidar A1M8.
    mmwave_port : str
        Serial port for TI IWR1443.
    """

    def __init__(
        self,
        esp32_bridge: object,
        lidar_port: str = "/dev/ttyUSB1",
        mmwave_port: str = "/dev/ttyUSB2",
    ) -> None:
        self._bridge = esp32_bridge
        self._lidar_port = lidar_port
        self._mmwave_port = mmwave_port

        self._state = SensorState()
        self._lock = threading.RLock()
        self._running = False

        self._lidar: Optional[object] = None
        self._rs_pipeline: Optional[object] = None
        self._mmwave_ser: Optional[object] = None

        self._threads: list[threading.Thread] = []

    # ── Lifecycle ───────────────────────────────────────────────────────
    def start(self) -> None:
        """Start all sensor acquisition threads."""
        self._running = True

        # LIDAR thread
        if _HAS_RPLIDAR:
            t = threading.Thread(target=self._lidar_loop, daemon=True, name="lidar")
            self._threads.append(t)
            t.start()

        # RealSense thread
        if _HAS_REALSENSE:
            t = threading.Thread(target=self._realsense_loop, daemon=True, name="realsense")
            self._threads.append(t)
            t.start()

        # mmWave thread
        if _HAS_SERIAL:
            t = threading.Thread(target=self._mmwave_loop, daemon=True, name="mmwave")
            self._threads.append(t)
            t.start()

        logger.info("SensorFusion started (%d threads)", len(self._threads))

    def stop(self) -> None:
        """Stop all acquisition threads and release hardware."""
        self._running = False
        for t in self._threads:
            t.join(timeout=5.0)
        if self._lidar and _HAS_RPLIDAR:
            try:
                self._lidar.stop()          # type: ignore[union-attr]
                self._lidar.disconnect()     # type: ignore[union-attr]
            except Exception:
                pass
        if self._rs_pipeline and _HAS_REALSENSE:
            try:
                self._rs_pipeline.stop()     # type: ignore[union-attr]
            except Exception:
                pass
        if self._mmwave_ser:
            try:
                self._mmwave_ser.close()     # type: ignore[union-attr]
            except Exception:
                pass
        logger.info("SensorFusion stopped")

    # ── Public read ─────────────────────────────────────────────────────
    def update(self) -> SensorState:
        """Merge ESP32 data with threaded sensor data and return a snapshot."""
        # Pull ESP32 data (ultrasonics, gas, battery)
        bridge_sensors = self._bridge.sensors  # type: ignore[attr-defined]
        with self._lock:
            self._state.us_front = bridge_sensors.us_front_cm
            self._state.us_rear = bridge_sensors.us_rear_cm
            self._state.us_left = bridge_sensors.us_left_cm
            self._state.us_right = bridge_sensors.us_right_cm
            self._state.battery_mv = bridge_sensors.battery_mv
            self._state.gas_ch4 = bridge_sensors.gas_ch4
            self._state.gas_co = bridge_sensors.gas_co

            # Classify gas hazard
            self._state.gas_hazard = self._classify_gas(
                bridge_sensors.gas_ch4, bridge_sensors.gas_co,
            )

            # Build obstacle list from ultrasonics
            self._state.obstacles = self._obstacles_from_ultrasonics()

            # Terrain classification
            self._state.terrain = self._classify_terrain()

            self._state.timestamp = time.monotonic()
            return SensorState(**self._state.__dict__)

    # ── Classification helpers ──────────────────────────────────────────
    @staticmethod
    def _classify_gas(ch4: int, co: int) -> GasHazard:
        if ch4 >= GAS_CH4_HIGH or co >= GAS_CO_HIGH:
            return GasHazard.HIGH
        if ch4 >= GAS_CH4_MODERATE or co >= GAS_CO_MODERATE:
            return GasHazard.MODERATE
        if ch4 >= GAS_CH4_LOW or co >= GAS_CO_LOW:
            return GasHazard.LOW
        return GasHazard.NONE

    def _obstacles_from_ultrasonics(self) -> list[ObstaclePoint]:
        obs: list[ObstaclePoint] = []
        s = self._state
        if 0 < s.us_front < OBSTACLE_NEAR_CM * 10:
            obs.append(ObstaclePoint(x=s.us_front * 10, y=0, source="us_front"))
        if 0 < s.us_rear < OBSTACLE_NEAR_CM * 10:
            obs.append(ObstaclePoint(x=-s.us_rear * 10, y=0, source="us_rear"))
        if 0 < s.us_left < OBSTACLE_NEAR_CM * 10:
            obs.append(ObstaclePoint(x=0, y=s.us_left * 10, source="us_left"))
        if 0 < s.us_right < OBSTACLE_NEAR_CM * 10:
            obs.append(ObstaclePoint(x=0, y=-s.us_right * 10, source="us_right"))
        return obs

    def _classify_terrain(self) -> TerrainType:
        """Simple terrain classification from depth data."""
        if self._state.depth_min_m > DEPTH_PIT_THRESH:
            return TerrainType.PIT
        if self._state.depth_mean_m < 0.3:
            return TerrainType.FLAT
        if self._state.depth_mean_m < 0.8:
            return TerrainType.ROUGH
        return TerrainType.UNKNOWN

    # ── LIDAR thread ────────────────────────────────────────────────────
    def _lidar_loop(self) -> None:
        try:
            self._lidar = RPLidar(self._lidar_port)
            logger.info("RPLidar connected on %s", self._lidar_port)
            for scan in self._lidar.iter_scans():      # type: ignore[union-attr]
                if not self._running:
                    break
                # scan: list of (quality, angle_deg, distance_mm)
                points = [(angle, dist) for _q, angle, dist in scan if dist > 0]
                with self._lock:
                    self._state.lidar_points = points
                    # Merge into obstacle list
                    for angle, dist in points:
                        if dist < 500:  # < 500 mm
                            rad = math.radians(angle)
                            self._state.obstacles.append(ObstaclePoint(
                                x=dist * math.cos(rad),
                                y=dist * math.sin(rad),
                                source="lidar",
                            ))
        except Exception as exc:
            logger.error("LIDAR error: %s", exc)

    # ── RealSense thread ────────────────────────────────────────────────
    def _realsense_loop(self) -> None:
        try:
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            pipeline.start(config)
            self._rs_pipeline = pipeline
            logger.info("RealSense D435i started")

            while self._running:
                frames = pipeline.wait_for_frames(timeout_ms=1000)
                depth_frame = frames.get_depth_frame()
                if not depth_frame:
                    continue

                # Convert to numpy for analysis
                depth_image = np.asanyarray(depth_frame.get_data())  # uint16, mm
                depth_m = depth_image.astype(np.float32) / 1000.0

                valid = depth_m[depth_m > 0.1]
                if len(valid) > 0:
                    with self._lock:
                        self._state.depth_min_m = float(np.min(valid))
                        self._state.depth_mean_m = float(np.mean(valid))

                # Simple human detection: look for blobs at ~0.5-3m in centre ROI
                h, w = depth_m.shape
                roi = depth_m[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4]
                person_mask = (roi > 0.5) & (roi < 3.0)
                person_pixels = np.count_nonzero(person_mask)
                if person_pixels > 2000:
                    mean_depth = float(np.mean(roi[person_mask]))
                    with self._lock:
                        self._state.humans = [HumanDetection(
                            x=mean_depth, y=0.0, z=0.0,
                            confidence=min(1.0, person_pixels / 10000),
                            source="realsense",
                        )]
                else:
                    with self._lock:
                        self._state.humans = []

        except Exception as exc:
            logger.error("RealSense error: %s", exc)

    # ── mmWave thread ───────────────────────────────────────────────────
    def _mmwave_loop(self) -> None:
        """Read TI IWR1443 point cloud via UART.

        The IWR1443 outputs TLV-framed data.  We parse the simplest point
        cloud TLV (type 1): each point is [x:f32, y:f32, z:f32, doppler:f32].
        """
        try:
            self._mmwave_ser = _serial.Serial(self._mmwave_port, 921600, timeout=0.1)   # type: ignore[union-attr]
            logger.info("mmWave radar connected on %s", self._mmwave_port)
        except Exception as exc:
            logger.error("mmWave serial open failed: %s", exc)
            return

        MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"
        buf = bytearray()

        while self._running:
            try:
                chunk = self._mmwave_ser.read(256)  # type: ignore[union-attr]
                if not chunk:
                    continue
                buf.extend(chunk)

                # Scan for magic word
                idx = buf.find(MAGIC)
                if idx < 0:
                    buf = buf[-len(MAGIC):]
                    continue
                buf = buf[idx:]

                # Need at least 40-byte header
                if len(buf) < 40:
                    continue

                total_packet_len = struct.unpack_from("<I", buf, 12)[0]
                if len(buf) < total_packet_len:
                    continue

                num_tlvs = struct.unpack_from("<I", buf, 36)[0]
                offset = 40
                points: list[tuple[float, float, float]] = []

                for _ in range(num_tlvs):
                    if offset + 8 > total_packet_len:
                        break
                    tlv_type, tlv_len = struct.unpack_from("<II", buf, offset)
                    offset += 8
                    if tlv_type == 1:  # detected points
                        num_points = tlv_len // 16
                        for p in range(num_points):
                            if offset + 16 > total_packet_len:
                                break
                            x, y, z, _doppler = struct.unpack_from("<ffff", buf, offset)
                            points.append((x, y, z))
                            offset += 16
                    else:
                        offset += tlv_len

                with self._lock:
                    self._state.radar_points = points
                    for x, y, z in points:
                        dist = math.sqrt(x * x + y * y + z * z)
                        if dist < 2.0:
                            self._state.obstacles.append(ObstaclePoint(
                                x=x * 1000, y=y * 1000, z=z * 1000,
                                source="mmwave",
                            ))

                buf = buf[total_packet_len:]
            except Exception as exc:
                logger.error("mmWave read error: %s", exc)
                time.sleep(0.5)
