"""
Flight Manager — MSP v1 protocol over UART to STM32 F405 flight controller.

The STM32 F405 runs Betaflight/INAV firmware and drives 8 brushless motors
for multi-rotor flight.  Communication uses the MultiWii Serial Protocol
(MSP) v1 over a UART link.

MSP v1 frame format:
    '$' 'M' '<'  — header (direction: '<' = to FC, '>' = from FC)
    [size:1]     — payload length
    [cmd:2]      — command id (little-endian uint16 sent as uint8 in MSPv1)
    [payload:N]  — data
    [crc:1]      — XOR of size, cmd, and all payload bytes
"""
from __future__ import annotations

import enum
import logging
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import serial

logger = logging.getLogger(__name__)

# ── MSP command IDs ─────────────────────────────────────────────────────────
MSP_API_VERSION    = 1
MSP_STATUS         = 101
MSP_RAW_IMU        = 102
MSP_ALTITUDE       = 109
MSP_ATTITUDE       = 108
MSP_RC             = 105
MSP_SET_RAW_RC     = 200
MSP_ARM            = 216   # custom / via SET_RAW_RC aux
MSP_ACC_CALIBRATION = 205
MSP_SET_MOTOR      = 214

# RC channel indices
CH_ROLL     = 0
CH_PITCH    = 1
CH_YAW      = 2
CH_THROTTLE = 3
CH_AUX1     = 4   # arm/disarm
CH_AUX2     = 5

# PWM values
PWM_MIN    = 1000
PWM_MID    = 1500
PWM_MAX    = 2000
ARM_VALUE  = 1800
DISARM_VALUE = 1000


class FlightState(enum.Enum):
    DISARMED   = "disarmed"
    ARMED      = "armed"
    TAKING_OFF = "taking_off"
    HOVERING   = "hovering"
    LANDING    = "landing"
    FAILSAFE   = "failsafe"


@dataclass
class IMUData:
    """Raw IMU reading from the flight controller."""
    acc_x: float = 0.0
    acc_y: float = 0.0
    acc_z: float = 0.0
    gyro_x: float = 0.0
    gyro_y: float = 0.0
    gyro_z: float = 0.0
    mag_x: float = 0.0
    mag_y: float = 0.0
    mag_z: float = 0.0
    timestamp: float = field(default_factory=time.monotonic)


@dataclass
class AttitudeData:
    """Euler attitude from FC (degrees × 10)."""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class AltitudeData:
    """Altitude estimate from FC."""
    alt_cm: int = 0
    vario_cms: int = 0


class FlightManager:
    """Interface to the STM32 F405 flight controller via MSP v1 UART.

    Parameters
    ----------
    port : str
        UART port (e.g. ``/dev/ttyAMA0``).
    baudrate : int
        Default 115200.
    failsafe_timeout : float
        Seconds without a valid FC response before entering failsafe.
    """

    def __init__(
        self,
        port: str = "/dev/ttyAMA0",
        baudrate: int = 115_200,
        failsafe_timeout: float = 2.0,
    ) -> None:
        self._port = port
        self._baudrate = baudrate
        self._failsafe_timeout = failsafe_timeout

        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._running = False

        self.state = FlightState.DISARMED
        self._rc_channels: list[int] = [PWM_MID] * 8
        self._rc_channels[CH_THROTTLE] = PWM_MIN
        self._rc_channels[CH_AUX1] = DISARM_VALUE

        self.imu = IMUData()
        self.attitude = AttitudeData()
        self.altitude = AltitudeData()

        self._last_fc_response: float = 0.0
        self._telemetry_thread: Optional[threading.Thread] = None

    # ── Connection ──────────────────────────────────────────────────────
    def open(self) -> None:
        """Open UART and start telemetry thread."""
        try:
            self._ser = serial.Serial(
                port=self._port,
                baudrate=self._baudrate,
                timeout=0.1,
            )
            logger.info("Flight controller connected on %s", self._port)
        except serial.SerialException as exc:
            logger.error("FC serial open failed: %s", exc)
            raise

        self._running = True
        self._last_fc_response = time.monotonic()
        self._telemetry_thread = threading.Thread(
            target=self._telemetry_loop, daemon=True, name="fc-telemetry",
        )
        self._telemetry_thread.start()

    def close(self) -> None:
        """Stop telemetry and close UART."""
        self._running = False
        if self._telemetry_thread:
            self._telemetry_thread.join(timeout=3.0)
        with self._lock:
            if self._ser and self._ser.is_open:
                self._ser.close()
        logger.info("Flight controller disconnected")

    # ── MSP frame construction / parsing ────────────────────────────────
    @staticmethod
    def _msp_encode(cmd: int, payload: bytes = b"") -> bytes:
        """Build an MSP v1 request frame ('$M<')."""
        size = len(payload)
        crc = size ^ cmd
        for b in payload:
            crc ^= b
        return b"$M<" + bytes([size, cmd]) + payload + bytes([crc & 0xFF])

    def _msp_send(self, cmd: int, payload: bytes = b"") -> None:
        with self._lock:
            if self._ser and self._ser.is_open:
                self._ser.write(self._msp_encode(cmd, payload))

    def _msp_read_response(self) -> Optional[tuple[int, bytes]]:
        """Try to read one MSP response frame.  Returns (cmd, payload) or None."""
        with self._lock:
            ser = self._ser
        if not ser or not ser.is_open:
            return None
        try:
            # Look for '$M>'
            header = ser.read(3)
            if header != b"$M>":
                return None
            meta = ser.read(2)
            if len(meta) < 2:
                return None
            size, cmd = meta[0], meta[1]
            payload = ser.read(size) if size > 0 else b""
            if len(payload) < size:
                return None
            crc_byte = ser.read(1)
            if len(crc_byte) < 1:
                return None
            crc = size ^ cmd
            for b in payload:
                crc ^= b
            if (crc & 0xFF) != crc_byte[0]:
                return None
            return cmd, payload
        except serial.SerialException:
            return None

    # ── RC channel helpers ──────────────────────────────────────────────
    def _send_rc(self) -> None:
        """Send current RC channel values to FC via MSP_SET_RAW_RC."""
        payload = struct.pack("<" + "H" * len(self._rc_channels), *self._rc_channels)
        self._msp_send(MSP_SET_RAW_RC, payload)

    def _set_channel(self, ch: int, value: int) -> None:
        self._rc_channels[ch] = max(PWM_MIN, min(PWM_MAX, value))

    # ── Public API ──────────────────────────────────────────────────────
    def arm(self) -> None:
        """Arm the flight controller."""
        if self.state == FlightState.FAILSAFE:
            logger.warning("Cannot arm in failsafe state")
            return
        self._set_channel(CH_THROTTLE, PWM_MIN)
        self._set_channel(CH_AUX1, ARM_VALUE)
        self._send_rc()
        time.sleep(0.5)
        self._send_rc()
        self.state = FlightState.ARMED
        logger.info("Flight controller ARMED")

    def disarm(self) -> None:
        """Disarm the flight controller."""
        self._set_channel(CH_THROTTLE, PWM_MIN)
        self._set_channel(CH_AUX1, DISARM_VALUE)
        self._send_rc()
        self.state = FlightState.DISARMED
        logger.info("Flight controller DISARMED")

    def set_attitude(
        self,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        throttle: float = 0.0,
    ) -> None:
        """Set desired attitude via RC channels.

        Parameters
        ----------
        roll, pitch, yaw : float
            Normalised commands in [-1.0, 1.0].
        throttle : float
            Normalised throttle in [0.0, 1.0].
        """
        self._set_channel(CH_ROLL,     int(PWM_MID + roll * 500))
        self._set_channel(CH_PITCH,    int(PWM_MID + pitch * 500))
        self._set_channel(CH_YAW,      int(PWM_MID + yaw * 500))
        self._set_channel(CH_THROTTLE, int(PWM_MIN + throttle * 1000))
        self._send_rc()

    def auto_takeoff(self, target_alt_cm: int = 150, ramp_time: float = 3.0) -> None:
        """Simple open-loop takeoff ramp."""
        self.state = FlightState.TAKING_OFF
        logger.info("Auto takeoff to %d cm", target_alt_cm)
        self.arm()
        steps = int(ramp_time / 0.05)
        for i in range(steps):
            if self.state == FlightState.FAILSAFE:
                return
            throttle = 0.3 + 0.3 * (i / steps)
            self.set_attitude(throttle=throttle)
            time.sleep(0.05)
        self.state = FlightState.HOVERING
        logger.info("Takeoff complete — hovering")

    def auto_land(self, descent_rate: float = 0.02) -> None:
        """Gradual throttle reduction until landing."""
        self.state = FlightState.LANDING
        logger.info("Auto landing initiated")
        throttle = 0.45
        while throttle > 0.1:
            if self.state == FlightState.FAILSAFE:
                return
            throttle -= descent_rate
            self.set_attitude(throttle=max(0.0, throttle))
            time.sleep(0.1)
        self.set_attitude(throttle=0.0)
        time.sleep(0.5)
        self.disarm()
        logger.info("Landing complete")

    def altitude_hold(self, target_cm: int = 150, kp: float = 0.003) -> None:
        """Simple P-controller altitude hold (call in a loop)."""
        error = target_cm - self.altitude.alt_cm
        throttle_adj = kp * error
        base_throttle = 0.45
        self.set_attitude(throttle=max(0.0, min(1.0, base_throttle + throttle_adj)))

    def read_imu(self) -> IMUData:
        """Request and return latest IMU data."""
        self._msp_send(MSP_RAW_IMU)
        return self.imu

    def read_altitude(self) -> AltitudeData:
        """Request and return latest altitude data."""
        self._msp_send(MSP_ALTITUDE)
        return self.altitude

    # ── Telemetry background loop ───────────────────────────────────────
    def _telemetry_loop(self) -> None:
        """Poll FC for attitude, altitude, and IMU at ~20 Hz."""
        queries = [MSP_ATTITUDE, MSP_ALTITUDE, MSP_RAW_IMU]
        idx = 0
        while self._running:
            self._msp_send(queries[idx % len(queries)])
            idx += 1
            resp = self._msp_read_response()
            if resp:
                self._last_fc_response = time.monotonic()
                cmd, payload = resp
                self._parse_telemetry(cmd, payload)
            # Failsafe check
            if time.monotonic() - self._last_fc_response > self._failsafe_timeout:
                if self.state not in (FlightState.DISARMED, FlightState.FAILSAFE):
                    logger.critical("FC failsafe — no response for %.1fs", self._failsafe_timeout)
                    self.state = FlightState.FAILSAFE
                    self._emergency_land()
            time.sleep(0.05)

    def _parse_telemetry(self, cmd: int, payload: bytes) -> None:
        if cmd == MSP_ATTITUDE and len(payload) >= 6:
            roll, pitch, yaw = struct.unpack("<hhh", payload[:6])
            self.attitude = AttitudeData(
                roll=roll / 10.0, pitch=pitch / 10.0, yaw=float(yaw),
            )
        elif cmd == MSP_ALTITUDE and len(payload) >= 6:
            alt, vario = struct.unpack("<ih", payload[:6])
            self.altitude = AltitudeData(alt_cm=alt, vario_cms=vario)
        elif cmd == MSP_RAW_IMU and len(payload) >= 18:
            vals = struct.unpack("<9h", payload[:18])
            self.imu = IMUData(
                acc_x=vals[0], acc_y=vals[1], acc_z=vals[2],
                gyro_x=vals[3], gyro_y=vals[4], gyro_z=vals[5],
                mag_x=vals[6], mag_y=vals[7], mag_z=vals[8],
            )

    def _emergency_land(self) -> None:
        """Immediate throttle cut on failsafe."""
        logger.critical("Emergency motor cut!")
        self._set_channel(CH_THROTTLE, PWM_MIN)
        self._set_channel(CH_AUX1, DISARM_VALUE)
        self._send_rc()
