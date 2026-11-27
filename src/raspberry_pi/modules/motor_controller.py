"""Brushless ESC propulsion and omni-wheel motor control for Astra Quad."""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

try:
    import pigpio  # type: ignore
except ImportError:
    pigpio = None

LOGGER = logging.getLogger(__name__)

PWM_MIN_US = 1000
PWM_MAX_US = 2000
PWM_FREQ_HZ = 400


@dataclass(frozen=True)
class MotorConfig:
    """Brushless motor and propeller configuration parameters."""

    kv: int = 1250
    voltage_v: float = 22.2
    max_rpm: int = 24000
    max_thrust_kgf: float = 2.50
    motor_pins: tuple[int, ...] = (4, 17, 27, 22, 5, 6)
    wheel_pins: tuple[int, ...] = (12, 13, 19, 16, 20, 21)


class MotorController:
    """Controls 6x brushless drone motors via ESC PWM and 6x omni-drive wheel motors."""

    def __init__(self, config: Optional[MotorConfig] = None, simulate: bool = False) -> None:
        """Initialize ESC and omni-wheel PWM channels."""
        self.config = config or MotorConfig()
        if len(self.config.motor_pins) != 6 or len(self.config.wheel_pins) != 6:
            raise ValueError("MotorConfig must define exactly 6 motor_pins and 6 wheel_pins.")
        self._simulate = simulate or pigpio is None
        self._pi = None if self._simulate else pigpio.pi()
        if not self._simulate and (self._pi is None or not self._pi.connected):
            LOGGER.warning("pigpio daemon unavailable; falling back to simulation mode.")
            self._simulate = True
        self._motor_pwms: List[int] = [PWM_MIN_US] * 6
        self._wheel_speeds: List[float] = [0.0] * 6
        self._emergency_stopped: bool = False
        self._init_pwm_channels()

    def _init_pwm_channels(self) -> None:
        """Configure ESC and wheel GPIO pins and arm ESCs at minimum throttle."""
        if self._simulate or self._pi is None:
            return
        try:
            for pin in self.config.motor_pins:
                self._pi.set_PWM_frequency(pin, PWM_FREQ_HZ)
                self._pi.set_servo_pulsewidth(pin, PWM_MIN_US)
            for pin in self.config.wheel_pins:
                self._pi.set_PWM_frequency(pin, 1000)
                self._pi.set_PWM_dutycycle(pin, 0)
        except Exception as exc:
            raise RuntimeError(f"Failed to initialize PWM channels: {exc}") from exc

    def set_esc_pwm(self, motor_idx: int, pulse_us: int) -> int:
        """Generate a clamped PWM pulse (1000-2000 us) for an individual ESC."""
        if self._emergency_stopped:
            raise RuntimeError("Emergency cutoff active; reset cutoff before commanding motors.")
        if not 0 <= motor_idx < 6:
            raise IndexError(f"motor_idx must be in 0..5, got {motor_idx}.")
        clamped = max(PWM_MIN_US, min(PWM_MAX_US, int(pulse_us)))
        self._motor_pwms[motor_idx] = clamped
        if not self._simulate and self._pi is not None:
            self._pi.set_servo_pulsewidth(self.config.motor_pins[motor_idx], clamped)
        return clamped

    def set_rpm(self, motor_idx: int, target_rpm: float, ramp_time_s: float = 0.0, steps: int = 10) -> int:
        """Set motor RPM with optional linear ramp-up or ramp-down."""
        if target_rpm < 0 or target_rpm > self.config.max_rpm:
            raise ValueError(f"target_rpm must be within 0..{self.config.max_rpm}.")
        if ramp_time_s < 0 or steps < 1:
            raise ValueError("ramp_time_s must be >= 0 and steps >= 1.")
        target_pwm = int(PWM_MIN_US + (target_rpm / self.config.max_rpm) * (PWM_MAX_US - PWM_MIN_US))
        start_pwm = self._motor_pwms[motor_idx]
        if ramp_time_s == 0.0 or start_pwm == target_pwm:
            return self.set_esc_pwm(motor_idx, target_pwm)
        dt = ramp_time_s / steps
        for step in range(1, steps + 1):
            interp = int(start_pwm + (target_pwm - start_pwm) * (step / steps))
            self.set_esc_pwm(motor_idx, interp)
            time.sleep(dt)
        return self._motor_pwms[motor_idx]

    def set_omni_drive(self, vx: float, vy: float, yaw_rate: float) -> List[float]:
        """Drive the 6 motorized omni-wheels for holonomic ground locomotion."""
        if self._emergency_stopped:
            raise RuntimeError("Emergency cutoff active; reset cutoff before driving wheels.")
        mix = [
            vx - vy - yaw_rate,
            vx + vy + yaw_rate,
            vx - yaw_rate,
            vx + yaw_rate,
            vx + vy - yaw_rate,
            vx - vy + yaw_rate,
        ]
        peak = max(1.0, *(abs(v) for v in mix))
        normalized = [max(-1.0, min(1.0, v / peak)) for v in mix]
        self._wheel_speeds = normalized
        if not self._simulate and self._pi is not None:
            for pin, speed in zip(self.config.wheel_pins, normalized):
                self._pi.set_PWM_dutycycle(pin, int(abs(speed) * 255))
        return list(self._wheel_speeds)

    def calculate_thrust(self, pwm_values: Optional[List[int]] = None) -> Dict[str, float]:
        """Estimate per-motor and total hexacopter thrust (kgf and N) from current PWM."""
        pwms = pwm_values if pwm_values is not None else self._motor_pwms
        if len(pwms) != 6:
            raise ValueError("Expected 6 PWM values for thrust calculation.")
        per_motor_kgf = [
            self.config.max_thrust_kgf * (((max(PWM_MIN_US, min(PWM_MAX_US, p)) - PWM_MIN_US) / 1000.0) ** 2)
            for p in pwms
        ]
        total_kgf = sum(per_motor_kgf)
        return {"total_kgf": round(total_kgf, 3), "total_n": round(total_kgf * 9.80665, 3)}

    def emergency_cutoff(self) -> None:
        """Immediately zero all 6 ESCs and 6 omni-wheels and latch cutoff state."""
        self._emergency_stopped = True
        self._motor_pwms = [PWM_MIN_US] * 6
        self._wheel_speeds = [0.0] * 6
        if not self._simulate and self._pi is not None:
            for pin in self.config.motor_pins:
                self._pi.set_servo_pulsewidth(pin, PWM_MIN_US)
            for pin in self.config.wheel_pins:
                self._pi.set_PWM_dutycycle(pin, 0)
        LOGGER.critical("EMERGENCY MOTOR CUTOFF ENGAGED.")

    def reset_cutoff(self) -> None:
        """Clear emergency cutoff latch after operator verification."""
        self._emergency_stopped = False

    def close(self) -> None:
        """Safely cut off motors and release pigpio resources."""
        self.emergency_cutoff()
        if not self._simulate and self._pi is not None:
            self._pi.stop()
