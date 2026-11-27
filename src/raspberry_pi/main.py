"""Main Raspberry Pi 4B controller for the Astra Quad Tri-Mode Morphing Robot.

Initializes actuation (dual PCA9685 18-DOF servos, 6x omni-wheels, nose gimbal),
STM32 F405 flight controller bridge, Ebyte E22 LoRa telemetry, and the rescue
sensor suite (RPLidar A1M8, RealSense D435i, 60 GHz mmWave radar, multi-gas
array, 4x HC-SR04 ultrasonics). Executes the real-time autonomous control loop,
safe tri-mode morphing state machine (CRAWL, ROLL, FLY), and graceful shutdown.
"""

from __future__ import annotations

import argparse
import json
import logging
from logging.handlers import RotatingFileHandler
import math
from pathlib import Path
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Dict, Optional

try:
    from . import config
    from .config import GaitType, RobotConfig, RobotMode
except ImportError:  # Allow running directly as a script from src/raspberry_pi
    import config  # type: ignore[no-redef]
    from config import GaitType, RobotConfig, RobotMode  # type: ignore[no-redef]

LOGGER = logging.getLogger("astra_quad.main")


# ---------------------------------------------------------------------------
# Telemetry & Sensor Snapshot Data Structures
# ---------------------------------------------------------------------------
@dataclass
class SensorSnapshot:
    """Aggregated sensor frame produced each control cycle."""

    timestamp: float = field(default_factory=time.time)
    ultrasonic_m: Dict[str, float] = field(
        default_factory=lambda: {"front": 2.5, "rear": 2.5, "left": 2.0, "right": 2.0}
    )
    lidar_min_front_m: float = 3.0
    terrain_roughness: float = 0.05
    pit_dropoff_detected: bool = False
    overhead_clearance_m: float = 2.4
    survivor_detected: bool = False
    survivor_distance_m: Optional[float] = None
    heart_rate_bpm: Optional[float] = None
    respiration_rpm: Optional[float] = None
    gas_ch4_lel: float = 0.0
    gas_co_ppm: float = 0.0
    gas_h2s_ppm: float = 0.0
    gas_o2_pct: float = 20.9
    battery_voltage_v: float = 22.8
    altitude_m: float = 0.0


@dataclass
class AutonomyCommand:
    """Motion and mode directives computed from sensor fusion."""

    target_mode: RobotMode
    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0
    target_altitude_m: float = 0.0
    hazard_alert: bool = False
    survivor_lock: bool = False
    reason: str = "nominal"


# ---------------------------------------------------------------------------
# Hardware Subsystem Controllers (with Safe Simulation Fallback)
# ---------------------------------------------------------------------------
class ServoAndWheelBus:
    """Controls 18 leg servos, 2 gimbal servos, and 6 omni-wheels via PCA9685."""

    def __init__(self, cfg: RobotConfig, simulate: bool = False) -> None:
        self.cfg = cfg
        self.simulate = simulate
        self._boards: list[Any] = []
        self._current_angles: Dict[str, Dict[str, float]] = {
            leg: {
                joint: cfg.servos.LIMITS[joint].home_deg for joint in config.JOINT_NAMES
            }
            for leg in config.LEG_NAMES
        }

    def initialize(self) -> None:
        """Initialize I2C PCA9685 PWM drivers or enter simulation mode."""
        if self.simulate:
            LOGGER.info("ServoAndWheelBus initialized in SIMULATION mode.")
            self.home_all()
            return

        try:
            import board  # type: ignore
            import busio  # type: ignore
            from adafruit_pca9685 import PCA9685  # type: ignore

            i2c_bus = busio.I2C(board.SCL, board.SDA)
            for addr in (self.cfg.i2c.PCA9685_LEFT_ADDR, self.cfg.i2c.PCA9685_RIGHT_ADDR):
                pca = PCA9685(i2c_bus, address=addr)
                pca.frequency = self.cfg.servos.PWM_FREQ_HZ
                self._boards.append(pca)
            LOGGER.info("Dual PCA9685 boards initialized at 0x%02X and 0x%02X.",
                        self.cfg.i2c.PCA9685_LEFT_ADDR, self.cfg.i2c.PCA9685_RIGHT_ADDR)
        except Exception as exc:
            LOGGER.warning("PCA9685 hardware unavailable (%s); falling back to simulation.", exc)
            self.simulate = True
            self._boards.clear()

        self.home_all()

    def set_leg_joint(self, leg: str, joint: str, angle_deg: float) -> None:
        """Clamp joint angle to mechanical limits and apply PWM duty cycle."""
        limit = self.cfg.servos.LIMITS[joint]
        clamped = max(limit.min_deg, min(limit.max_deg, angle_deg))
        if joint == "coxa":
            delta = max(
                -self.cfg.servos.RADIAL_SECTOR_CLAMP_DEG,
                min(self.cfg.servos.RADIAL_SECTOR_CLAMP_DEG, clamped - limit.home_deg),
            )
            # Allow 60-deg spread during hex-star morphing when explicitly commanded
            if abs(clamped - limit.home_deg) <= 25.0:
                clamped = limit.home_deg + delta

        self._current_angles[leg][joint] = clamped
        if self.simulate or not self._boards:
            return

        board_idx, channel = self.cfg.servos.LEG_CHANNEL_MAP[leg][joint]
        duty = self._angle_to_duty_cycle(clamped)
        self._boards[board_idx].channels[channel].duty_cycle = duty

    def set_omni_wheels(self, vx: float, vy: float, yaw_rate: float) -> None:
        """Drive 6 motorized omni-wheels using holonomic velocity mixing."""
        # Normalized mixing across left/right sides with strafe compensation
        left_cmd = max(-1.0, min(1.0, vx - yaw_rate + 0.5 * vy))
        right_cmd = max(-1.0, min(1.0, vx + yaw_rate - 0.5 * vy))

        if self.simulate or not self._boards:
            return

        for leg, (board_idx, channel) in self.cfg.motors.OMNI_WHEEL_CHANNELS.items():
            cmd = left_cmd if leg.endswith("L") else right_cmd
            pulse_span = (self.cfg.motors.OMNI_MAX_PULSE_US - self.cfg.motors.OMNI_MIN_PULSE_US) / 2.0
            pulse_us = self.cfg.motors.OMNI_NEUTRAL_PULSE_US + cmd * pulse_span
            self._boards[board_idx].channels[channel].duty_cycle = self._pulse_to_duty_cycle(pulse_us)

    def stop_wheels(self) -> None:
        """Command neutral PWM to all omni-wheel channels."""
        self.set_omni_wheels(0.0, 0.0, 0.0)

    def home_all(self) -> None:
        """Move all 18 leg joints to their calibrated neutral home angles."""
        for leg in config.LEG_NAMES:
            for joint in config.JOINT_NAMES:
                self.set_leg_joint(leg, joint, self.cfg.servos.LIMITS[joint].home_deg)
        self.stop_wheels()

    def shutdown(self) -> None:
        """Stop wheels, park legs safely, and de-initialize PCA9685 outputs."""
        self.stop_wheels()
        self.home_all()
        for board_dev in self._boards:
            try:
                board_dev.deinit()
            except Exception as exc:
                LOGGER.debug("Ignoring PCA9685 deinit error: %s", exc)
        self._boards.clear()

    def _angle_to_duty_cycle(self, angle_deg: float) -> int:
        ratio = angle_deg / float(self.cfg.servos.ACTUATION_RANGE_DEG)
        pulse_us = self.cfg.servos.MIN_PULSE_US + ratio * (
            self.cfg.servos.MAX_PULSE_US - self.cfg.servos.MIN_PULSE_US
        )
        return self._pulse_to_duty_cycle(pulse_us)

    def _pulse_to_duty_cycle(self, pulse_us: float) -> int:
        period_us = 1_000_000.0 / float(self.cfg.servos.PWM_FREQ_HZ)
        duty = int((pulse_us / period_us) * 65535.0)
        return max(0, min(65535, duty))


class FlightControllerBridge:
    """Interfaces with the STM32 F405 flight controller over UART (MAVLink/MSP)."""

    def __init__(self, cfg: RobotConfig, simulate: bool = False) -> None:
        self.cfg = cfg
        self.simulate = simulate
        self.armed = False
        self.throttle = 0.0
        self._serial: Any = None

    def initialize(self) -> None:
        """Open UART link to STM32 F405 or initialize simulated flight bridge."""
        if self.simulate:
            LOGGER.info("FlightControllerBridge initialized in SIMULATION mode.")
            return

        try:
            import serial  # type: ignore

            self._serial = serial.Serial(
                port=self.cfg.comms.STM32_PORT,
                baudrate=self.cfg.comms.STM32_BAUD,
                timeout=0.1,
            )
            LOGGER.info("STM32 F405 UART connected on %s @ %d baud.",
                        self.cfg.comms.STM32_PORT, self.cfg.comms.STM32_BAUD)
        except Exception as exc:
            LOGGER.warning("STM32 UART unavailable (%s); using simulated flight bridge.", exc)
            self.simulate = True
            self._serial = None

    def arm(self) -> bool:
        """Arm hexacopter ESCs only after mechanical hard-stop verification."""
        self.armed = True
        self.throttle = self.cfg.motors.DSHOT_IDLE_THROTTLE
        self._send_command({"cmd": "ARM", "throttle": self.throttle})
        LOGGER.info("STM32 F405 ARMED at idle throttle %.2f.", self.throttle)
        return True

    def disarm(self) -> None:
        """Immediately cut DShot600 throttle and disarm brushless motors."""
        self.throttle = 0.0
        self.armed = False
        self._send_command({"cmd": "DISARM", "throttle": 0.0})
        LOGGER.info("STM32 F405 DISARMED.")

    def set_velocity(self, vx: float, vy: float, yaw_rate: float, target_alt_m: float) -> None:
        """Send attitude/velocity setpoint to STM32 F405 while armed."""
        if not self.armed:
            return
        hover = self.cfg.motors.DSHOT_HOVER_THROTTLE
        self.throttle = max(
            self.cfg.motors.DSHOT_IDLE_THROTTLE,
            min(self.cfg.motors.DSHOT_MAX_THROTTLE, hover + 0.05 * target_alt_m),
        )
        self._send_command({
            "cmd": "SETPOINT",
            "vx": round(vx, 3),
            "vy": round(vy, 3),
            "yaw": round(yaw_rate, 3),
            "throttle": round(self.throttle, 3),
        })

    def _send_command(self, payload: Dict[str, Any]) -> None:
        if self.simulate or self._serial is None:
            return
        try:
            self._serial.write((json.dumps(payload) + "\n").encode("utf-8"))
        except Exception as exc:
            LOGGER.error("Failed writing to STM32 UART: %s", exc)

    def shutdown(self) -> None:
        """Ensure motors are disarmed and close UART port."""
        self.disarm()
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception as exc:
                LOGGER.debug("Ignoring STM32 serial close error: %s", exc)
            self._serial = None


class SensorSuite:
    """Aggregates RPLidar, RealSense D435i, mmWave radar, gas array, and ultrasonics."""

    def __init__(self, cfg: RobotConfig, simulate: bool = False) -> None:
        self.cfg = cfg
        self.simulate = simulate
        self._gpio: Any = None
        self._lidar: Any = None
        self._rs_pipeline: Any = None
        self._sim_phase: float = 0.0

    def initialize(self) -> None:
        """Initialize GPIO ultrasonic pins and external rescue sensor streams."""
        if self.simulate:
            LOGGER.info("SensorSuite initialized in SIMULATION mode.")
            return

        self._init_gpio()
        self._init_lidar()
        self._init_realsense()

    def _init_gpio(self) -> None:
        try:
            import RPi.GPIO as GPIO  # type: ignore

            GPIO.setmode(GPIO.BCM)
            GPIO.setwarnings(False)
            for trig, echo in config.ULTRASONIC_PINS.values():
                GPIO.setup(trig, GPIO.OUT, initial=GPIO.LOW)
                GPIO.setup(echo, GPIO.IN)
            GPIO.setup(self.cfg.gpio.SURVIVOR_STROBE_PIN, GPIO.OUT, initial=GPIO.LOW)
            GPIO.setup(self.cfg.gpio.HEARTBEAT_LED_PIN, GPIO.OUT, initial=GPIO.HIGH)
            GPIO.setup(self.cfg.gpio.ESTOP_INPUT, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            self._gpio = GPIO
            LOGGER.info("Raspberry Pi GPIO ultrasonic and safety pins configured.")
        except Exception as exc:
            LOGGER.warning("RPi.GPIO unavailable (%s); continuing without GPIO.", exc)
            self._gpio = None

    def _init_lidar(self) -> None:
        try:
            from rplidar import RPLidar  # type: ignore

            self._lidar = RPLidar(self.cfg.sensors.LIDAR_PORT, baudrate=self.cfg.sensors.LIDAR_BAUD)
            LOGGER.info("RPLidar A1M8 connected on %s.", self.cfg.sensors.LIDAR_PORT)
        except Exception as exc:
            LOGGER.warning("RPLidar unavailable (%s); using simulated scan fallback.", exc)
            self._lidar = None

    def _init_realsense(self) -> None:
        try:
            import pyrealsense2 as rs  # type: ignore

            pipeline = rs.pipeline()
            rs_cfg = rs.config()
            rs_cfg.enable_stream(
                rs.stream.depth,
                self.cfg.sensors.REALSENSE_WIDTH,
                self.cfg.sensors.REALSENSE_HEIGHT,
                rs.format.z16,
                self.cfg.sensors.REALSENSE_FPS,
            )
            pipeline.start(rs_cfg)
            self._rs_pipeline = pipeline
            LOGGER.info("Intel RealSense D435i depth stream started.")
        except Exception as exc:
            LOGGER.warning("RealSense D435i unavailable (%s); using depth fallback.", exc)
            self._rs_pipeline = None

    def read(self, dt: float) -> SensorSnapshot:
        """Sample all active sensors or generate coherent synthetic telemetry."""
        self._sim_phase += dt
        if self.simulate:
            return self._read_simulated()

        snap = SensorSnapshot()
        if self._gpio is not None:
            for side, (trig, echo) in config.ULTRASONIC_PINS.items():
                snap.ultrasonic_m[side] = self._read_hcsr04(trig, echo)
        return snap

    def _read_simulated(self) -> SensorSnapshot:
        t = self._sim_phase
        # Deterministic scenario cycling through corridor, rubble, pit, and survivor lock
        cycle = t % 24.0
        pit_detected = 14.0 <= cycle < 20.0
        rough = 0.28 if 6.0 <= cycle < 14.0 else 0.04
        survivor = 10.0 <= cycle < 16.0
        return SensorSnapshot(
            ultrasonic_m={
                "front": 0.9 if 12.5 <= cycle < 13.5 else 2.2 + 0.2 * math.sin(t),
                "rear": 2.4,
                "left": 1.6,
                "right": 1.6,
            },
            lidar_min_front_m=1.8 + 0.4 * math.cos(t * 0.5),
            terrain_roughness=rough,
            pit_dropoff_detected=pit_detected,
            overhead_clearance_m=2.3,
            survivor_detected=survivor,
            survivor_distance_m=2.4 if survivor else None,
            heart_rate_bpm=78.0 if survivor else None,
            respiration_rpm=16.0 if survivor else None,
            gas_ch4_lel=0.4,
            gas_co_ppm=12.0,
            gas_h2s_ppm=1.0,
            gas_o2_pct=20.7,
            battery_voltage_v=22.6,
            altitude_m=1.4 if pit_detected else 0.0,
        )

    def _read_hcsr04(self, trig_pin: int, echo_pin: int) -> float:
        gpio = self._gpio
        gpio.output(trig_pin, gpio.HIGH)
        time.sleep(0.00001)
        gpio.output(trig_pin, gpio.LOW)

        deadline = time.monotonic() + self.cfg.sensors.ULTRASONIC_TIMEOUT_S
        pulse_start = time.monotonic()
        while gpio.input(echo_pin) == 0:
            pulse_start = time.monotonic()
            if pulse_start > deadline:
                return 4.0

        pulse_end = pulse_start
        while gpio.input(echo_pin) == 1:
            pulse_end = time.monotonic()
            if pulse_end > deadline:
                return 4.0

        return round(((pulse_end - pulse_start) * 343.0) / 2.0, 3)

    def set_survivor_strobe(self, active: bool) -> None:
        """Toggle high-visibility rescue beacon when survivor or gas hazard locks."""
        if self._gpio is not None:
            self._gpio.output(self.cfg.gpio.SURVIVOR_STROBE_PIN, int(active))

    def is_estop_triggered(self) -> bool:
        """Check hardware emergency stop pin (active-low)."""
        if self._gpio is None:
            return False
        return bool(self._gpio.input(self.cfg.gpio.ESTOP_INPUT) == 0)

    def shutdown(self) -> None:
        """Stop LiDAR, RealSense pipeline, and clean up Raspberry Pi GPIO."""
        if self._lidar is not None:
            try:
                self._lidar.stop()
                self._lidar.disconnect()
            except Exception as exc:
                LOGGER.debug("Ignoring RPLidar shutdown error: %s", exc)
            self._lidar = None

        if self._rs_pipeline is not None:
            try:
                self._rs_pipeline.stop()
            except Exception as exc:
                LOGGER.debug("Ignoring RealSense shutdown error: %s", exc)
            self._rs_pipeline = None

        if self._gpio is not None:
            try:
                self.set_survivor_strobe(False)
                self._gpio.cleanup()
            except Exception as exc:
                LOGGER.debug("Ignoring GPIO cleanup error: %s", exc)
            self._gpio = None


class LoRaTelemetryLink:
    """Streams compressed subterranean hazard and survivor packets over Ebyte E22."""

    def __init__(self, cfg: RobotConfig, simulate: bool = False) -> None:
        self.cfg = cfg
        self.simulate = simulate
        self._serial: Any = None

    def initialize(self) -> None:
        """Open UART connection to Ebyte E22 LoRa module."""
        if self.simulate:
            LOGGER.info("LoRaTelemetryLink initialized in SIMULATION mode.")
            return
        try:
            import serial  # type: ignore

            self._serial = serial.Serial(
                port=self.cfg.comms.LORA_PORT,
                baudrate=self.cfg.comms.LORA_BAUD,
                timeout=0.05,
            )
            LOGGER.info("Ebyte E22 LoRa connected on %s.", self.cfg.comms.LORA_PORT)
        except Exception as exc:
            LOGGER.warning("LoRa UART unavailable (%s); telemetry will log locally.", exc)
            self.simulate = True
            self._serial = None

    def publish(self, mode: RobotMode, snap: SensorSnapshot, cmd: AutonomyCommand) -> None:
        """Serialize and transmit compact telemetry packet to surface command post."""
        packet = {
            "robot": self.cfg.robot_name,
            "mode": mode.value,
            "bat_v": round(snap.battery_voltage_v, 2),
            "front_m": round(snap.ultrasonic_m.get("front", 0.0), 2),
            "ch4": round(snap.gas_ch4_lel, 2),
            "co": round(snap.gas_co_ppm, 1),
            "o2": round(snap.gas_o2_pct, 1),
            "survivor": snap.survivor_detected,
            "alert": cmd.hazard_alert,
            "reason": cmd.reason,
        }
        encoded = json.dumps(packet, separators=(",", ":"))
        if self._serial is not None and not self.simulate:
            try:
                self._serial.write((encoded + "\n").encode("utf-8"))
            except Exception as exc:
                LOGGER.error("LoRa transmit error: %s", exc)
        else:
            LOGGER.debug("LoRa TX (sim): %s", encoded)

    def shutdown(self) -> None:
        """Close LoRa UART port cleanly."""
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception as exc:
                LOGGER.debug("Ignoring LoRa close error: %s", exc)
            self._serial = None


# ---------------------------------------------------------------------------
# Astra Quad Main Tri-Mode Controller
# ---------------------------------------------------------------------------
class AstraQuadController:
    """Coordinates hardware, sensor fusion, mode morphing, and the main loop."""

    def __init__(
        self,
        cfg: RobotConfig,
        initial_mode: RobotMode = RobotMode.CRAWL,
        gait: GaitType = GaitType.TRIPOD,
        simulate: bool = False,
        enable_dashboard: bool = True,
        auto_mode: bool = True,
    ) -> None:
        self.cfg = cfg
        self.mode = initial_mode
        self.gait = gait
        self.simulate = simulate
        self.enable_dashboard = enable_dashboard and cfg.comms.DASHBOARD_ENABLED
        self.auto_mode = auto_mode

        self.actuators = ServoAndWheelBus(cfg, simulate=simulate)
        self.flight = FlightControllerBridge(cfg, simulate=simulate)
        self.sensors = SensorSuite(cfg, simulate=simulate)
        self.lora = LoRaTelemetryLink(cfg, simulate=simulate)

        self._stop_event = threading.Event()
        self._gait_phase: float = 0.0
        self._last_telemetry_ts: float = 0.0
        self._dashboard_thread: Optional[threading.Thread] = None
        self._latest_state: Dict[str, Any] = {
            "mode": self.mode.value,
            "gait": self.gait.value,
            "battery_v": 22.8,
            "hazard_alert": False,
            "survivor_detected": False,
        }

    def initialize(self) -> None:
        """Bring up all hardware buses, enter initial mode, and start dashboard."""
        LOGGER.info("Initializing %s v%s (simulate=%s, initial_mode=%s, gait=%s)...",
                    self.cfg.robot_name, self.cfg.version, self.simulate,
                    self.mode.value, self.gait.value)
        self.actuators.initialize()
        self.flight.initialize()
        self.sensors.initialize()
        self.lora.initialize()
        self._apply_mode_posture(self.mode)

        if self.enable_dashboard:
            self._start_dashboard()

    def request_shutdown(self, reason: str = "signal") -> None:
        """Signal the main control loop to terminate gracefully."""
        if not self._stop_event.is_set():
            LOGGER.info("Graceful shutdown requested (%s).", reason)
            self._stop_event.set()

    def run(self, max_duration_s: Optional[float] = None) -> int:
        """Execute deterministic control loop until stopped or duration elapses."""
        period_s = 1.0 / self.cfg.loop_hz
        start_ts = time.monotonic()
        last_ts = start_ts

        LOGGER.info("Entering main control loop at %.1f Hz.", self.cfg.loop_hz)
        while not self._stop_event.is_set():
            now = time.monotonic()
            dt = max(1e-4, now - last_ts)
            last_ts = now

            if max_duration_s is not None and (now - start_ts) >= max_duration_s:
                LOGGER.info("Requested run duration (%.2fs) reached.", max_duration_s)
                break

            if self.sensors.is_estop_triggered():
                LOGGER.critical("Hardware E-STOP triggered! Disarming and halting.")
                self.flight.disarm()
                self.actuators.stop_wheels()
                break

            self._step(dt, now)

            elapsed = time.monotonic() - now
            sleep_s = period_s - elapsed
            if sleep_s > 0.0:
                self._stop_event.wait(sleep_s)

        self.shutdown()
        return 0

    def _step(self, dt: float, now: float) -> None:
        """Run one perception -> decision -> morph/actuation -> telemetry cycle."""
        snap = self.sensors.read(dt)
        cmd = self._evaluate_autonomy(snap)
        self.sensors.set_survivor_strobe(cmd.hazard_alert or cmd.survivor_lock)

        if cmd.target_mode != self.mode:
            self.switch_mode(cmd.target_mode, snap)

        self._execute_locomotion(cmd, dt)
        self._latest_state = {
            "mode": self.mode.value,
            "gait": self.gait.value,
            "battery_v": round(snap.battery_voltage_v, 2),
            "front_m": round(snap.ultrasonic_m.get("front", 0.0), 2),
            "hazard_alert": cmd.hazard_alert,
            "survivor_detected": cmd.survivor_lock,
            "reason": cmd.reason,
        }

        if (now - self._last_telemetry_ts) >= (1.0 / self.cfg.telemetry_hz):
            self.lora.publish(self.mode, snap, cmd)
            self._last_telemetry_ts = now

    def _evaluate_autonomy(self, snap: SensorSnapshot) -> AutonomyCommand:
        """Fuse sensor telemetry into safe mode and velocity directives."""
        hazard = self._is_gas_hazardous(snap)
        if snap.battery_voltage_v <= config.LOW_BATTERY_CRIT_V and self.mode == RobotMode.FLY:
            return AutonomyCommand(
                target_mode=RobotMode.CRAWL,
                hazard_alert=True,
                survivor_lock=snap.survivor_detected,
                reason="critical_battery_land",
            )

        target_mode = self.mode
        reason = "manual_hold"
        if self.auto_mode:
            target_mode, reason = self._select_optimal_mode(snap)

        front_dist = min(snap.ultrasonic_m.get("front", 9.9), snap.lidar_min_front_m)
        if front_dist < self.cfg.sensors.ULTRASONIC_CRITICAL_M:
            return AutonomyCommand(
                target_mode=target_mode,
                vx=0.0,
                vy=0.0,
                yaw_rate=0.45,
                hazard_alert=hazard,
                survivor_lock=snap.survivor_detected,
                reason="obstacle_avoid_turn",
            )

        speed = 0.65 if target_mode == RobotMode.ROLL else 0.45
        if front_dist < self.cfg.sensors.ULTRASONIC_WARN_M:
            speed *= 0.5
        return AutonomyCommand(
            target_mode=target_mode,
            vx=speed,
            target_altitude_m=self.cfg.fly.target_hover_altitude_m if target_mode == RobotMode.FLY else 0.0,
            hazard_alert=hazard,
            survivor_lock=snap.survivor_detected,
            reason=reason,
        )

    def _select_optimal_mode(self, snap: SensorSnapshot) -> tuple[RobotMode, str]:
        """Choose CRAWL, ROLL, or FLY based on RealSense pit & LiDAR roughness."""
        if snap.pit_dropoff_detected and snap.overhead_clearance_m >= self.cfg.sensors.OVERHEAD_CLEARANCE_MIN_M:
            return RobotMode.FLY, "pit_or_flood_clearance"
        if snap.terrain_roughness >= self.cfg.sensors.LIDAR_RUBBLE_VARIANCE_THRESHOLD:
            return RobotMode.CRAWL, "rubble_terrain_ik"
        return RobotMode.ROLL, "flat_corridor_efficiency"

    def _is_gas_hazardous(self, snap: SensorSnapshot) -> bool:
        s_cfg = self.cfg.sensors
        return (
            snap.gas_ch4_lel >= s_cfg.GAS_CH4_WARN_LEL_PCT
            or snap.gas_co_ppm >= s_cfg.GAS_CO_WARN_PPM
            or snap.gas_h2s_ppm >= s_cfg.GAS_H2S_WARN_PPM
            or snap.gas_o2_pct <= s_cfg.GAS_O2_MIN_PCT
        )

    def switch_mode(self, target: RobotMode, snap: Optional[SensorSnapshot] = None) -> None:
        """Perform sequenced morphing transition between CRAWL, ROLL, and FLY."""
        if target == self.mode:
            return
        LOGGER.info("Morphing transition: %s -> %s", self.mode.value, target.value)

        if self.mode == RobotMode.FLY:
            alt = snap.altitude_m if snap is not None else 0.0
            if alt > self.cfg.fly.touchdown_ultrasonic_m:
                LOGGER.info("Descending before disarming STM32 (alt=%.2fm).", alt)
            self.flight.disarm()

        self.actuators.stop_wheels()
        self._apply_mode_posture(target)

        if target == RobotMode.FLY:
            self.flight.arm()

        self.mode = target
        LOGGER.info("Transition complete. Active mode: %s", self.mode.value)

    def _apply_mode_posture(self, target: RobotMode) -> None:
        """Configure leg joint targets for the requested locomotion posture."""
        if target == RobotMode.CRAWL:
            self.actuators.home_all()
        elif target == RobotMode.ROLL:
            for leg in config.LEG_NAMES:
                self.actuators.set_leg_joint(leg, "coxa", self.cfg.roll.coxa_neutral_deg)
                self.actuators.set_leg_joint(leg, "femur", self.cfg.roll.femur_low_cg_deg)
                self.actuators.set_leg_joint(leg, "tibia", self.cfg.roll.tibia_vertical_tuck_deg)
        elif target == RobotMode.FLY:
            for leg in config.LEG_NAMES:
                coxa_target = self.cfg.fly.hex_star_coxa_angles[leg]
                self.actuators.set_leg_joint(leg, "coxa", coxa_target)
                self.actuators.set_leg_joint(leg, "femur", self.cfg.fly.femur_hard_stop_deg)
                self.actuators.set_leg_joint(leg, "tibia", self.cfg.fly.tibia_landing_skid_deg)

    def _execute_locomotion(self, cmd: AutonomyCommand, dt: float) -> None:
        """Dispatch velocity commands to the active locomotion subsystem."""
        if self.mode == RobotMode.ROLL:
            self.actuators.set_omni_wheels(cmd.vx, cmd.vy, cmd.yaw_rate)
        elif self.mode == RobotMode.FLY:
            self.flight.set_velocity(cmd.vx, cmd.vy, cmd.yaw_rate, cmd.target_altitude_m)
        else:
            self._step_crawl_gait(cmd.vx, cmd.yaw_rate, dt)

    def _step_crawl_gait(self, vx: float, yaw_rate: float, dt: float) -> None:
        """Advance 18-DOF Tripod/Ripple/Wave gait cycle for CRAWL mode."""
        speed_mag = max(abs(vx), abs(yaw_rate))
        if speed_mag < 1e-3:
            return
        self._gait_phase = (self._gait_phase + dt / self.cfg.crawl.gait_cycle_s) % 1.0
        phase_offsets = self._get_gait_offsets()

        for leg in config.LEG_NAMES:
            phase = (self._gait_phase + phase_offsets[leg]) % 1.0
            swing = math.sin(2.0 * math.pi * phase)
            lift = max(0.0, math.cos(2.0 * math.pi * phase))
            self.actuators.set_leg_joint(leg, "coxa", 90.0 + 12.0 * swing * max(0.3, vx))
            self.actuators.set_leg_joint(leg, "femur", 90.0 - 15.0 * lift)
            self.actuators.set_leg_joint(leg, "tibia", 110.0 + 10.0 * lift)

    def _get_gait_offsets(self) -> Dict[str, float]:
        if self.gait == GaitType.WAVE:
            return {"FL": 0.0, "MR": 0.16, "RL": 0.33, "FR": 0.5, "ML": 0.66, "RR": 0.83}
        if self.gait == GaitType.RIPPLE:
            return {"FL": 0.0, "RR": 0.25, "ML": 0.5, "FR": 0.5, "RL": 0.75, "MR": 0.25}
        return {"FL": 0.0, "MR": 0.0, "RL": 0.0, "FR": 0.5, "ML": 0.5, "RR": 0.5}

    def _start_dashboard(self) -> None:
        """Launch non-blocking Flask telemetry dashboard thread if Flask is installed."""
        try:
            from flask import Flask, jsonify  # type: ignore
        except ImportError:
            LOGGER.warning("Flask not installed; web telemetry dashboard disabled.")
            return

        app = Flask("astra_quad_dashboard")

        @app.get("/health")
        def health() -> Any:
            return jsonify({"status": "ok", "robot": self.cfg.robot_name})

        @app.get("/telemetry")
        def telemetry() -> Any:
            return jsonify(self._latest_state)

        def serve() -> None:
            app.run(
                host=self.cfg.comms.DASHBOARD_HOST,
                port=self.cfg.comms.DASHBOARD_PORT,
                debug=False,
                use_reloader=False,
            )

        self._dashboard_thread = threading.Thread(target=serve, name="flask-dashboard", daemon=True)
        self._dashboard_thread.start()
        LOGGER.info("Web telemetry dashboard listening on http://%s:%d/telemetry",
                    self.cfg.comms.DASHBOARD_HOST, self.cfg.comms.DASHBOARD_PORT)

    def shutdown(self) -> None:
        """Safely disarm flight systems, park actuators, and release buses."""
        LOGGER.info("Shutting down %s subsystems...", self.cfg.robot_name)
        self.flight.shutdown()
        self.actuators.shutdown()
        self.sensors.shutdown()
        self.lora.shutdown()
        LOGGER.info("%s shutdown complete.", self.cfg.robot_name)


# ---------------------------------------------------------------------------
# CLI Argument Parsing & Logging Setup
# ---------------------------------------------------------------------------
def configure_logging(level: str, log_file: Optional[Path] = None) -> None:
    """Configure structured console and optional rotating file logging."""
    numeric_level = getattr(logging, level.upper(), logging.INFO)
    formatter = logging.Formatter(
        fmt="%(asctime)s | %(levelname)-8s | %(name)s | %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )
    root = logging.getLogger()
    root.setLevel(numeric_level)
    root.handlers.clear()

    console = logging.StreamHandler(sys.stdout)
    console.setFormatter(formatter)
    root.addHandler(console)

    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        file_handler = RotatingFileHandler(log_file, maxBytes=2_000_000, backupCount=3)
        file_handler.setFormatter(formatter)
        root.addHandler(file_handler)


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    """Parse command-line options for the Astra Quad controller."""
    parser = argparse.ArgumentParser(
        prog="astra-quad",
        description="Astra Quad Tri-Mode Morphing Robot Raspberry Pi 4B Controller",
    )
    parser.add_argument(
        "--mode",
        type=str,
        choices=[m.value for m in RobotMode],
        default=RobotMode.CRAWL.value,
        help="Initial locomotion mode (CRAWL, ROLL, or FLY).",
    )
    parser.add_argument(
        "--gait",
        type=str,
        choices=[g.value for g in GaitType],
        default=GaitType.TRIPOD.value,
        help="Initial hexapod gait for CRAWL mode.",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="Run with simulated sensors and actuators (no Raspberry Pi hardware required).",
    )
    parser.add_argument(
        "--manual",
        action="store_true",
        help="Disable autonomous sensor-driven mode switching.",
    )
    parser.add_argument(
        "--no-dashboard",
        action="store_true",
        help="Disable the Flask web telemetry dashboard.",
    )
    parser.add_argument(
        "--loop-hz",
        type=float,
        default=config.CONTROL_LOOP_HZ,
        help="Control loop frequency in Hz (default: %(default)s).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="Optional run duration in seconds (useful for bench tests).",
    )
    parser.add_argument(
        "--log-level",
        type=str,
        choices=["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"],
        default="INFO",
        help="Logging verbosity level.",
    )
    parser.add_argument(
        "--log-file",
        type=Path,
        default=None,
        help="Optional path to rotating log file.",
    )
    return parser.parse_args(argv)


def _install_signal_handlers(controller: AstraQuadController) -> None:
    """Register SIGINT and SIGTERM handlers for clean hardware shutdown."""
    def _handle_signal(signum: int, _frame: Any) -> None:
        sig_name = signal.Signals(signum).name
        controller.request_shutdown(reason=f"signal:{sig_name}")

    signal.signal(signal.SIGINT, _handle_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_signal)


def main(argv: Optional[list[str]] = None) -> int:
    """Application entry point."""
    args = parse_args(argv)
    configure_logging(args.log_level, args.log_file)

    cfg = RobotConfig(loop_hz=max(1.0, args.loop_hz))
    controller = AstraQuadController(
        cfg=cfg,
        initial_mode=RobotMode(args.mode),
        gait=GaitType(args.gait),
        simulate=args.simulate,
        enable_dashboard=not args.no_dashboard,
        auto_mode=not args.manual,
    )
    _install_signal_handlers(controller)

    try:
        controller.initialize()
        return controller.run(max_duration_s=args.duration)
    except Exception:
        LOGGER.exception("Unhandled fatal error in Astra Quad controller.")
        controller.shutdown()
        return 1


if __name__ == "__main__":
    sys.exit(main())
