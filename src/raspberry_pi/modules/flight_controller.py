"""STM32 F405 flight controller interface using the MultiWii Serial Protocol (MSP)."""

from __future__ import annotations

import logging
import struct
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

try:
    import serial  # type: ignore
except ImportError:
    serial = None

LOGGER = logging.getLogger(__name__)

MSP_HEADER = b"$M<"
MSP_STATUS = 101
MSP_RAW_GPS = 106
MSP_ALTITUDE = 109
MSP_SET_RAW_RC = 200
MSP_SET_HEAD = 211


@dataclass
class TelemetrySnapshot:
    """Barometer altitude, GPS fix, and failsafe state from the STM32 F405."""

    altitude_m: float = 0.0
    vario_mps: float = 0.0
    gps_fix: bool = False
    satellites: int = 0
    latitude: float = 0.0
    longitude: float = 0.0
    failsafe_active: bool = False


class FlightController:
    """Interfaces with an STM32 F405 running Betaflight/INAV over UART MSP."""

    def __init__(self, port: str = "/dev/serial0", baudrate: int = 115200, simulate: bool = False) -> None:
        """Open UART connection to the STM32 F405 or fall back to simulation."""
        self.port = port
        self.baudrate = baudrate
        self._simulate = simulate or serial is None
        self._serial = None
        if not self._simulate and serial is not None:
            try:
                self._serial = serial.Serial(port, baudrate, timeout=0.1)
            except Exception as exc:
                LOGGER.warning("Unable to open %s (%s); using simulated FC.", port, exc)
                self._simulate = True
        self._armed = False
        self._alt_hold = False
        self._target_alt_m = 0.0
        self._last_heartbeat = time.monotonic()
        self._rc_channels = [1500, 1500, 1500, 1000, 1000, 1000, 1000, 1000]
        self._sim_telemetry = TelemetrySnapshot()

    @staticmethod
    def build_msp_packet(command: int, payload: bytes = b"") -> bytes:
        """Encode an MSP v1 frame with XOR checksum."""
        size = len(payload)
        if size > 255:
            raise ValueError("MSP v1 payload cannot exceed 255 bytes.")
        checksum = size ^ command
        for byte in payload:
            checksum ^= byte
        return MSP_HEADER + struct.pack("<BB", size, command) + payload + struct.pack("<B", checksum)

    def _send_msp(self, command: int, payload: bytes = b"") -> Optional[bytes]:
        """Transmit an MSP frame and read an optional response frame."""
        packet = self.build_msp_packet(command, payload)
        if self._simulate or self._serial is None:
            self._last_heartbeat = time.monotonic()
            return b""
        try:
            self._serial.write(packet)
            header = self._serial.read(5)
            if len(header) < 5 or header[:3] != b"$M>":
                return None
            length = header[3]
            body = self._serial.read(length + 1)
            self._last_heartbeat = time.monotonic()
            return body[:-1] if len(body) == length + 1 else None
        except Exception as exc:
            raise RuntimeError(f"MSP communication failed on {self.port}: {exc}") from exc

    def arm(self) -> bool:
        """Arm the STM32 F405 via AUX1 channel after safety throttle check."""
        self._rc_channels[3] = 1000  # Force minimum throttle before arming
        self._rc_channels[4] = 1800  # AUX1 high -> ARM
        self._send_msp(MSP_SET_RAW_RC, struct.pack("<8H", *self._rc_channels))
        self._armed = True
        return self._armed

    def disarm(self) -> bool:
        """Disarm the flight controller and cut throttle to minimum."""
        self._rc_channels[3] = 1000
        self._rc_channels[4] = 1000
        self._alt_hold = False
        self._send_msp(MSP_SET_RAW_RC, struct.pack("<8H", *self._rc_channels))
        self._armed = False
        return not self._armed

    def set_attitude(self, roll: float, pitch: float, yaw: float, throttle: float) -> Tuple[int, int, int, int]:
        """Send normalized attitude (-1..1 for R/P/Y) and throttle (0..1) via MSP_SET_RAW_RC."""
        if not self._armed:
            raise RuntimeError("Flight controller must be armed before setting attitude.")
        for name, val in (("roll", roll), ("pitch", pitch), ("yaw", yaw)):
            if not -1.0 <= val <= 1.0:
                raise ValueError(f"{name} must be in [-1.0, 1.0], got {val}.")
        if not 0.0 <= throttle <= 1.0:
            raise ValueError(f"throttle must be in [0.0, 1.0], got {throttle}.")
        self._rc_channels[0] = int(1500 + roll * 500)
        self._rc_channels[1] = int(1500 + pitch * 500)
        self._rc_channels[2] = int(1500 + yaw * 500)
        self._rc_channels[3] = int(1000 + throttle * 1000)
        self._send_msp(MSP_SET_RAW_RC, struct.pack("<8H", *self._rc_channels))
        if self._simulate:
            self._sim_telemetry.altitude_m = max(0.0, self._sim_telemetry.altitude_m + (throttle - 0.5) * 0.4)
        return tuple(self._rc_channels[:4])  # type: ignore[return-value]

    def set_altitude_hold(self, enabled: bool, target_alt_m: Optional[float] = None) -> bool:
        """Enable or disable barometer altitude hold mode via AUX2."""
        self._alt_hold = enabled
        if target_alt_m is not None:
            if target_alt_m < 0:
                raise ValueError("target_alt_m cannot be negative.")
            self._target_alt_m = target_alt_m
        self._rc_channels[5] = 1800 if enabled else 1000
        self._send_msp(MSP_SET_RAW_RC, struct.pack("<8H", *self._rc_channels))
        return self._alt_hold

    def read_sensors(self) -> TelemetrySnapshot:
        """Read barometer altitude and GPS fix data from the STM32 F405."""
        if self._simulate:
            return self._sim_telemetry
        alt_raw = self._send_msp(MSP_ALTITUDE)
        gps_raw = self._send_msp(MSP_RAW_GPS)
        snap = TelemetrySnapshot(failsafe_active=self.check_failsafe()["failsafe"])
        if alt_raw and len(alt_raw) >= 6:
            alt_cm, vario_cms = struct.unpack("<ih", alt_raw[:6])
            snap.altitude_m, snap.vario_mps = alt_cm / 100.0, vario_cms / 100.0
        if gps_raw and len(gps_raw) >= 10:
            fix, sats, lat_e7, lon_e7 = struct.unpack("<BBii", gps_raw[:10])
            snap.gps_fix, snap.satellites = bool(fix), sats
            snap.latitude, snap.longitude = lat_e7 / 1e7, lon_e7 / 1e7
        return snap

    def check_failsafe(self, link_timeout_s: float = 1.0) -> Dict[str, bool]:
        """Evaluate heartbeat timeout and trigger emergency disarm if link is lost."""
        timed_out = (time.monotonic() - self._last_heartbeat) > link_timeout_s
        if timed_out and self._armed:
            LOGGER.error("FC link timeout (> %.2fs); engaging failsafe disarm.", link_timeout_s)
            self.disarm()
        return {"armed": self._armed, "alt_hold": self._alt_hold, "failsafe": timed_out}

    def close(self) -> None:
        """Disarm safely and close the UART port."""
        if self._armed:
            self.disarm()
        if self._serial is not None:
            self._serial.close()
