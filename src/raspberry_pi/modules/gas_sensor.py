"""Multi-gas hazard monitoring array for CH4, CO, H2S, and O2 underground telemetry."""

from __future__ import annotations

import json
import logging
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Optional

try:
    from smbus2 import SMBus
except ImportError:  # pragma: no cover - optional hardware dependency
    SMBus = None  # type: ignore[assignment, misc]


logger = logging.getLogger(__name__)

DEFAULT_THRESHOLDS: dict[str, dict[str, float]] = {
    "CH4": {"warning": 1.8, "critical": 5.0},    # % LEL
    "CO": {"warning": 35.0, "critical": 50.0},    # ppm
    "H2S": {"warning": 10.0, "critical": 20.0},   # ppm
    "O2": {"warning": 19.5, "critical": 18.0},    # % vol (low-oxygen alert)
}

ALERT_CODES = {"CH4": "CH4_HAZARD", "CO": "CO_TOXIC", "H2S": "H2S_TOXIC", "O2": "O2_LOW"}


class GasSensorArray:
    """I2C/ADC multi-gas array monitor with calibration, thresholding, and hazard logging."""

    CHANNELS: tuple[str, ...] = ("CH4", "CO", "H2S", "O2")

    def __init__(
        self,
        i2c_bus: int = 1,
        adc_address: int = 0x48,
        log_path: Optional[Path | str] = None,
        alert_callback: Optional[Callable[[list[dict[str, Any]]], None]] = None,
    ) -> None:
        self.i2c_bus = i2c_bus
        self.adc_address = adc_address
        self.log_path = Path(log_path) if log_path is not None else None
        self.alert_callback = alert_callback
        self._offsets: dict[str, float] = {gas: 0.0 for gas in self.CHANNELS}
        self._gains: dict[str, float] = {gas: 1.0 for gas in self.CHANNELS}

    def calibrate(self, clean_air_readings: dict[str, float], expected_o2: float = 20.9) -> None:
        """Apply zero-baseline calibration for toxic gases and span calibration for O2."""
        for gas in ("CH4", "CO", "H2S"):
            if gas in clean_air_readings:
                self._offsets[gas] = float(clean_air_readings[gas])
        o2_raw = clean_air_readings.get("O2")
        if o2_raw is not None and o2_raw > 0.0:
            self._gains["O2"] = expected_o2 / float(o2_raw)
        logger.info("Gas array calibrated (offsets=%s, gains=%s)", self._offsets, self._gains)

    def read_concentrations(self, simulated_raw: Optional[dict[str, float]] = None) -> dict[str, float]:
        """Read calibrated concentrations for CH4 (%LEL), CO (ppm), H2S (ppm), and O2 (%)."""
        raw = simulated_raw if simulated_raw is not None else self._read_adc_channels()
        return {
            gas: round(max(0.0, (float(raw.get(gas, 0.0)) - self._offsets[gas]) * self._gains[gas]), 2)
            for gas in self.CHANNELS
        }

    def _read_adc_channels(self) -> dict[str, float]:
        """Read raw gas values over I2C from the 4-channel ADC."""
        if SMBus is None:
            raise RuntimeError("smbus2 is not installed; provide simulated_raw or install smbus2")
        values: dict[str, float] = {}
        try:
            with SMBus(self.i2c_bus) as bus:
                for ch, gas in enumerate(self.CHANNELS):
                    raw_word = bus.read_word_data(self.adc_address, ch)
                    values[gas] = ((raw_word & 0xFF) << 8 | (raw_word >> 8)) * 0.01
        except OSError as exc:
            logger.error("I2C read error at 0x%02x on bus %d: %s", self.adc_address, self.i2c_bus, exc)
            raise
        return values

    @staticmethod
    def _normalize_reading(reading: dict[str, float]) -> dict[str, float]:
        alias_map = {"ch4_lel": "CH4", "co_ppm": "CO", "h2s_ppm": "H2S", "o2_pct": "O2"}
        normalized: dict[str, float] = {}
        for key, val in reading.items():
            gas = alias_map.get(key, key.upper())
            if gas in DEFAULT_THRESHOLDS:
                normalized[gas] = float(val)
        return normalized

    def evaluate(self, reading: dict[str, float]) -> dict[str, Any]:
        """Evaluate gas readings against mine safety limits and return primary alert summary."""
        normalized = self._normalize_reading(reading)
        alerts = self.check_alerts(normalized)
        primary = alerts[0]["code"] if alerts else "SAFE"
        return {"alert": primary, "is_safe": not alerts, "alerts": alerts}

    def check_alerts(self, readings: dict[str, float]) -> list[dict[str, Any]]:
        """Evaluate normalized gas readings against safety thresholds and trigger callbacks."""
        alerts: list[dict[str, Any]] = []
        for gas, value in readings.items():
            limits = DEFAULT_THRESHOLDS.get(gas)
            if limits is None:
                continue
            is_low_o2 = gas == "O2"
            if (value <= limits["critical"]) if is_low_o2 else (value >= limits["critical"]):
                level, limit = "CRITICAL", limits["critical"]
            elif (value <= limits["warning"]) if is_low_o2 else (value >= limits["warning"]):
                level, limit = "WARNING", limits["warning"]
            else:
                continue
            alerts.append({"gas": gas, "code": ALERT_CODES[gas], "level": level, "value": value, "limit": limit})

        if alerts:
            logger.warning("Gas hazard alerts triggered: %s", alerts)
            if self.alert_callback is not None:
                self.alert_callback(alerts)
        return alerts

    def log_reading(self, readings: dict[str, float], alerts: list[dict[str, Any]]) -> None:
        """Append a timestamped JSONL hazard telemetry entry when log_path is configured."""
        if self.log_path is None:
            return
        entry = {"timestamp": datetime.now(timezone.utc).isoformat(), "readings": readings, "alerts": alerts}
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(entry) + "\n")
        except OSError as exc:
            logger.error("Failed to write gas telemetry log %s: %s", self.log_path, exc)

    def sample(self, simulated_raw: Optional[dict[str, float]] = None) -> dict[str, Any]:
        """Perform one complete read, threshold check, and log cycle."""
        readings = self.read_concentrations(simulated_raw=simulated_raw)
        alerts = self.check_alerts(readings)
        self.log_reading(readings, alerts)
        return {"readings": readings, "alerts": alerts, "hazard_active": bool(alerts)}


GasMonitor = GasSensorArray
