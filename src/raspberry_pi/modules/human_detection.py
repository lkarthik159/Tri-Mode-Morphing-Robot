"""60 GHz TI IWR1443 mmWave radar module for through-rubble human vital-sign detection."""

from __future__ import annotations

import logging
import math
import struct
from typing import Any, Callable, Optional, Sequence

import numpy as np

try:
    import serial
except ImportError:  # pragma: no cover - optional hardware dependency
    serial = None  # type: ignore[assignment]


logger = logging.getLogger(__name__)
MAGIC_WORD = b"\x02\x01\x04\x03\x06\x05\x08\x07"


class HumanDetector:
    """UART driver and micro-Doppler vitals processor for TI IWR1443 60 GHz mmWave radar."""

    def __init__(
        self,
        port: str = "/dev/ttyAMA0",
        baudrate: int = 921600,
        timeout: float = 0.5,
        confidence_threshold: float = 0.65,
        beacon_callback: Optional[Callable[[dict[str, Any]], None]] = None,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.confidence_threshold = confidence_threshold
        self.beacon_callback = beacon_callback
        self._serial: Optional[Any] = None
        self._rx_buffer = bytearray()

    def connect(self) -> bool:
        """Open UART serial link to the IWR1443 mmWave radar module."""
        if serial is None:
            logger.error("pyserial is not installed; cannot open %s", self.port)
            return False
        try:
            self._serial = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout)
            logger.info("Connected to IWR1443 mmWave radar on %s @ %d baud", self.port, self.baudrate)
            return True
        except Exception as exc:  # noqa: BLE001 - pyserial raises SerialException/OSError
            logger.exception("Failed to connect mmWave UART %s: %s", self.port, exc)
            self._serial = None
            return False

    def disconnect(self) -> None:
        """Close the UART connection cleanly."""
        if self._serial is not None:
            try:
                self._serial.close()
            except OSError as exc:
                logger.warning("Error closing mmWave UART: %s", exc)
            finally:
                self._serial = None

    def read_uart_frame(self) -> Optional[dict[str, Any]]:
        """Read and parse one binary TLV packet from the IWR1443 UART stream."""
        if self._serial is None:
            return None
        try:
            chunk = self._serial.read(512)
            if chunk:
                self._rx_buffer.extend(chunk)
        except OSError as exc:
            logger.error("UART read failure on %s: %s", self.port, exc)
            return None

        idx = self._rx_buffer.find(MAGIC_WORD)
        if idx < 0:
            if len(self._rx_buffer) > 4096:
                del self._rx_buffer[:-len(MAGIC_WORD)]
            return None
        if idx > 0:
            del self._rx_buffer[:idx]
        if len(self._rx_buffer) < 40:
            return None

        total_len = struct.unpack_from("<I", self._rx_buffer, 12)[0]
        if total_len < 40 or len(self._rx_buffer) < total_len:
            return None
        packet = bytes(self._rx_buffer[:total_len])
        del self._rx_buffer[:total_len]
        return {
            "packet_len": total_len,
            "num_detected": struct.unpack_from("<I", packet, 28)[0],
            "payload": packet[40:],
        }

    def extract_vital_signs(self, phase_signal: Sequence[float], sample_rate_hz: float = 20.0) -> tuple[float, float]:
        """Extract respiration rate (rpm) and heart rate (bpm) via micro-Doppler FFT."""
        samples = np.asarray(phase_signal, dtype=np.float64)
        if samples.size < 16 or sample_rate_hz <= 0.0:
            return 0.0, 0.0
        windowed = (samples - np.mean(samples)) * np.hanning(samples.size)
        freqs = np.fft.rfftfreq(samples.size, d=1.0 / sample_rate_hz)
        spectrum = np.abs(np.fft.rfft(windowed))
        resp_hz = self._peak_freq_in_band(freqs, spectrum, 0.10, 0.60)
        heart_hz = self._peak_freq_in_band(freqs, spectrum, 0.80, 2.50)
        return round(resp_hz * 60.0, 1), round(heart_hz * 60.0, 1)

    @staticmethod
    def _peak_freq_in_band(freqs: np.ndarray, spectrum: np.ndarray, low_hz: float, high_hz: float) -> float:
        mask = (freqs >= low_hz) & (freqs <= high_hz)
        return float(freqs[mask][int(np.argmax(spectrum[mask]))]) if np.any(mask) else 0.0

    @staticmethod
    def estimate_distance_and_angle(x_m: float, y_m: float, z_m: float = 0.0) -> tuple[float, float]:
        """Compute slant range (meters) and azimuth angle (degrees) from radar coordinates."""
        return round(math.sqrt(x_m * x_m + y_m * y_m + z_m * z_m), 3), round(math.degrees(math.atan2(x_m, y_m)), 2)

    @staticmethod
    def score_confidence(snr_db: float, respiration_rpm: float, heart_rate_bpm: float) -> float:
        """Compute normalized [0.0, 1.0] human presence confidence score."""
        snr_score = min(max((snr_db - 3.0) / 18.0, 0.0), 1.0)
        resp_ok = 1.0 if 8.0 <= respiration_rpm <= 34.0 else 0.0
        heart_ok = 1.0 if 45.0 <= heart_rate_bpm <= 160.0 else 0.0
        return round(min(max(0.50 * snr_score + 0.30 * resp_ok + 0.20 * heart_ok, 0.0), 1.0), 3)

    def process_target(
        self, x_m: float, y_m: float, snr_db: float, phase_signal: Sequence[float],
        sample_rate_hz: float = 20.0, through_rubble: bool = True,
    ) -> dict[str, Any]:
        """Run full through-rubble survivor detection, vitals extraction, and beacon trigger."""
        resp_rpm, hr_bpm = self.extract_vital_signs(phase_signal, sample_rate_hz)
        distance_m, angle_deg = self.estimate_distance_and_angle(x_m, y_m)
        confidence = self.score_confidence(snr_db, resp_rpm, hr_bpm)
        human_present = confidence >= self.confidence_threshold
        result: dict[str, Any] = {
            "human_present": human_present, "through_rubble": through_rubble,
            "distance_m": distance_m, "angle_deg": angle_deg,
            "respiration_rpm": resp_rpm, "heart_rate_bpm": hr_bpm,
            "confidence": confidence, "beacon_triggered": False,
        }
        if human_present:
            result["beacon_triggered"] = self.trigger_beacon(result)
        return result

    def trigger_beacon(self, detection: dict[str, Any]) -> bool:
        """Trigger survivor alert beacon and invoke registered callback."""
        logger.warning(
            "SURVIVOR DETECTED (conf=%.2f, dist=%.2fm, ang=%.1fdeg, HR=%.1fbpm, RR=%.1frpm)",
            detection["confidence"], detection["distance_m"], detection["angle_deg"],
            detection["heart_rate_bpm"], detection["respiration_rpm"],
        )
        if self.beacon_callback is not None:
            try:
                self.beacon_callback(detection)
            except Exception as exc:  # noqa: BLE001
                logger.error("Beacon callback failed: %s", exc)
                return False
        return True
