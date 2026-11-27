"""
ESP32 Serial Bridge — Binary command protocol over USB serial.

Communicates with ESP32 DevKit V1 running Arduino firmware via a compact
binary packet protocol at 115200 baud.

Packet format (RPi → ESP32):
    [0xAA][0x55][CMD_ID:1][LENGTH:1][PAYLOAD:N][CRC8:1]

Response format (ESP32 → RPi):
    [0xAA][0x55][RESP_ID:1][LENGTH:1][PAYLOAD:N][CRC8:1]
"""
from __future__ import annotations

import logging
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import serial
import serial.tools.list_ports

logger = logging.getLogger(__name__)

# ── Protocol constants ──────────────────────────────────────────────────────
HEADER = bytes([0xAA, 0x55])
CMD_SET_SINGLE_LEG  = 0x01
CMD_SET_ALL_LEGS    = 0x02
CMD_SET_WHEELS      = 0x03
CMD_SET_MODE        = 0x04
CMD_HOME_ALL        = 0x05
CMD_EMERGENCY_STOP  = 0x06
CMD_SET_GIMBAL      = 0x07
CMD_HEARTBEAT       = 0x09

RESP_SENSOR_DATA    = 0x81
RESP_ACK            = 0x82

MODE_CRAWL = 0
MODE_ROLL  = 1
MODE_FLY   = 2

_CRC8_TABLE: list[int] = []


def _build_crc_table() -> None:
    """Pre-compute CRC-8/MAXIM table (poly 0x31)."""
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc << 1) ^ 0x31 if crc & 0x80 else crc << 1
            crc &= 0xFF
        _CRC8_TABLE.append(crc)


_build_crc_table()


def crc8(data: bytes) -> int:
    """Compute CRC-8/MAXIM over *data*."""
    crc = 0x00
    for b in data:
        crc = _CRC8_TABLE[crc ^ b]
    return crc


@dataclass
class SensorReading:
    """Latest snapshot from the ESP32 sensor data packet (0x81)."""
    us_front_cm: int = 0
    us_rear_cm: int = 0
    us_left_cm: int = 0
    us_right_cm: int = 0
    battery_mv: int = 0
    gas_ch4: int = 0
    gas_co: int = 0
    mode: int = 0
    timestamp: float = field(default_factory=time.monotonic)


class ESP32SerialBridge:
    """Thread-safe binary command bridge to the ESP32 motor controller.

    Parameters
    ----------
    port : str
        Serial port path (e.g. ``/dev/ttyUSB0``).
    baudrate : int
        Default 115200.
    reconnect_interval : float
        Seconds between reconnect attempts when the link is lost.
    heartbeat_interval : float
        Seconds between automatic heartbeat packets.
    """

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 115_200,
        reconnect_interval: float = 2.0,
        heartbeat_interval: float = 1.0,
    ) -> None:
        self._port = port
        self._baudrate = baudrate
        self._reconnect_interval = reconnect_interval
        self._heartbeat_interval = heartbeat_interval

        self._ser: Optional[serial.Serial] = None
        self._lock = threading.Lock()
        self._running = False

        self._sensors = SensorReading()
        self._sensor_lock = threading.RLock()

        self._rx_thread: Optional[threading.Thread] = None
        self._hb_thread: Optional[threading.Thread] = None

    # ── Connection management ───────────────────────────────────────────
    def open(self) -> None:
        """Open serial port and start background threads."""
        self._connect()
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True, name="esp32-rx")
        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True, name="esp32-hb")
        self._rx_thread.start()
        self._hb_thread.start()
        logger.info("ESP32 bridge started on %s @ %d baud", self._port, self._baudrate)

    def close(self) -> None:
        """Stop threads and close port."""
        self._running = False
        if self._rx_thread:
            self._rx_thread.join(timeout=3.0)
        if self._hb_thread:
            self._hb_thread.join(timeout=3.0)
        with self._lock:
            if self._ser and self._ser.is_open:
                self._ser.close()
        logger.info("ESP32 bridge closed")

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._ser is not None and self._ser.is_open

    def _connect(self) -> None:
        with self._lock:
            try:
                self._ser = serial.Serial(
                    port=self._port,
                    baudrate=self._baudrate,
                    timeout=0.05,
                    write_timeout=0.5,
                )
                self._ser.reset_input_buffer()
                logger.info("Serial connected: %s", self._port)
            except serial.SerialException as exc:
                logger.error("Serial open failed: %s", exc)
                self._ser = None

    def _reconnect(self) -> None:
        with self._lock:
            if self._ser:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
        logger.warning("Attempting reconnect in %.1fs…", self._reconnect_interval)
        time.sleep(self._reconnect_interval)
        self._connect()

    # ── Packet construction ─────────────────────────────────────────────
    def _build_packet(self, cmd_id: int, payload: bytes = b"") -> bytes:
        """Build a complete binary packet with header, length, and CRC."""
        body = bytes([cmd_id, len(payload)]) + payload
        return HEADER + body + bytes([crc8(body)])

    def _send_raw(self, packet: bytes) -> bool:
        """Write *packet* to serial under lock.  Returns True on success."""
        with self._lock:
            if not self._ser or not self._ser.is_open:
                return False
            try:
                self._ser.write(packet)
                return True
            except serial.SerialException as exc:
                logger.error("Write error: %s", exc)
                return False

    # ── Public command API ──────────────────────────────────────────────
    def send_leg_angles(self, leg_id: int, coxa: float, femur: float, tibia: float) -> bool:
        """Set angles (degrees) for a single leg (0-5).

        Angles are encoded as int16 × 10 (0.1° resolution).
        """
        payload = struct.pack("<Bhhh", leg_id,
                              int(round(coxa * 10)),
                              int(round(femur * 10)),
                              int(round(tibia * 10)))
        return self._send_raw(self._build_packet(CMD_SET_SINGLE_LEG, payload))

    def send_all_legs(self, angles: list[tuple[float, float, float]]) -> bool:
        """Set angles for all 6 legs at once.

        *angles* is a list of 6 (coxa, femur, tibia) tuples in degrees.
        Order: FR, MR, RR, FL, ML, RL.
        """
        if len(angles) != 6:
            raise ValueError(f"Expected 6 leg tuples, got {len(angles)}")
        parts: list[int] = []
        for c, f, t in angles:
            parts.extend([int(round(c * 10)), int(round(f * 10)), int(round(t * 10))])
        payload = struct.pack("<18h", *parts)
        return self._send_raw(self._build_packet(CMD_SET_ALL_LEGS, payload))

    def send_wheel_speeds(self, speeds: list[float]) -> bool:
        """Set 6 omni-wheel speeds (-100.0 … +100.0 %).

        Order: FR, MR, RR, FL, ML, RL.
        """
        if len(speeds) != 6:
            raise ValueError(f"Expected 6 speed values, got {len(speeds)}")
        vals = [int(round(max(-1000, min(1000, s * 10)))) for s in speeds]
        payload = struct.pack("<6h", *vals)
        return self._send_raw(self._build_packet(CMD_SET_WHEELS, payload))

    def send_mode(self, mode: int) -> bool:
        """Switch locomotion mode (0=CRAWL, 1=ROLL, 2=FLY)."""
        return self._send_raw(self._build_packet(CMD_SET_MODE, bytes([mode])))

    def send_home(self) -> bool:
        """Move all servos to home position."""
        return self._send_raw(self._build_packet(CMD_HOME_ALL))

    def send_estop(self) -> bool:
        """Emergency stop — immediately disable all outputs."""
        return self._send_raw(self._build_packet(CMD_EMERGENCY_STOP))

    def send_heartbeat(self) -> bool:
        """Send a heartbeat ping to keep the ESP32 watchdog happy."""
        return self._send_raw(self._build_packet(CMD_HEARTBEAT))

    def send_gimbal(self, yaw: float, pitch: float) -> bool:
        """Set camera gimbal angles in degrees."""
        payload = struct.pack("<hh", int(round(yaw * 10)), int(round(pitch * 10)))
        return self._send_raw(self._build_packet(CMD_SET_GIMBAL, payload))

    # ── Sensor reading ──────────────────────────────────────────────────
    @property
    def sensors(self) -> SensorReading:
        """Return a copy of the latest sensor reading."""
        with self._sensor_lock:
            return SensorReading(**self._sensors.__dict__)

    # ── Background threads ──────────────────────────────────────────────
    def _hb_loop(self) -> None:
        """Periodically send heartbeats."""
        while self._running:
            if self.is_connected:
                self.send_heartbeat()
            time.sleep(self._heartbeat_interval)

    def _rx_loop(self) -> None:
        """Continuously read and parse incoming packets from ESP32."""
        buf = bytearray()
        while self._running:
            if not self.is_connected:
                self._reconnect()
                continue
            try:
                with self._lock:
                    if self._ser and self._ser.in_waiting:
                        chunk = self._ser.read(min(self._ser.in_waiting, 256))
                    else:
                        chunk = b""
            except serial.SerialException:
                self._reconnect()
                continue

            if not chunk:
                time.sleep(0.005)
                continue

            buf.extend(chunk)
            # Parse complete packets out of the buffer
            while len(buf) >= 5:  # minimum: header(2)+cmd(1)+len(1)+crc(1)
                # Scan for header
                idx = buf.find(HEADER)
                if idx < 0:
                    buf.clear()
                    break
                if idx > 0:
                    buf = buf[idx:]
                if len(buf) < 4:
                    break
                resp_id = buf[2]
                length = buf[3]
                total = 4 + length + 1  # header+cmd+len + payload + crc
                if len(buf) < total:
                    break
                packet = bytes(buf[:total])
                buf = buf[total:]
                # Verify CRC
                expected_crc = crc8(packet[2:-1])
                if packet[-1] != expected_crc:
                    logger.warning("CRC mismatch: got 0x%02X, want 0x%02X", packet[-1], expected_crc)
                    continue
                self._handle_response(resp_id, packet[4:4 + length])

    def _handle_response(self, resp_id: int, payload: bytes) -> None:
        """Dispatch a validated response payload."""
        if resp_id == RESP_SENSOR_DATA and len(payload) >= 15:
            vals = struct.unpack("<HHHHHHHb", payload[:15])
            with self._sensor_lock:
                self._sensors = SensorReading(
                    us_front_cm=vals[0],
                    us_rear_cm=vals[1],
                    us_left_cm=vals[2],
                    us_right_cm=vals[3],
                    battery_mv=vals[4],
                    gas_ch4=vals[5],
                    gas_co=vals[6],
                    mode=vals[7],
                )
        elif resp_id == RESP_ACK and len(payload) >= 2:
            acked_cmd, status = payload[0], payload[1]
            level = logging.DEBUG if status == 0 else logging.WARNING
            logger.log(level, "ACK cmd=0x%02X status=%d", acked_cmd, status)
        else:
            logger.debug("Unknown response 0x%02X len=%d", resp_id, len(payload))
