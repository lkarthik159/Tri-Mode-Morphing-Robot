"""Servo controller module for the Astra Quad 18-DOF Tri-Mode Morphing Robot.

This module drives 18 high-torque digital servos (3-DOF per leg: coxa, femur,
tibia) across two daisy-chained PCA9685 16-channel 12-bit PWM controllers on
the Raspberry Pi 4B I2C bus (default addresses ``0x40`` and ``0x41``).

Features implemented:
    * Dual PCA9685 initialization with hardware (`adafruit_pca9685` / `smbus2`)
      and deterministic software-simulation backends.
    * Per-servo angle clamping, calibration trim offsets, inversion, and
      microsecond-to-PWM duty-cycle conversion.
    * Analytical 3-DOF leg inverse kinematics with radial sector clamping
      (±15°) to prevent adjacent leg collisions, plus forward kinematics.
    * Tripod, Ripple, and Wave gait generators with configurable walking speed,
      stride length, step height, and body clearance.
    * 3-axis body attitude stabilization and control (pitch, roll, yaw).
    * Smooth cosine/cubic pose interpolation and sequenced tri-mode morphing
      poses (Crawl, Lock & Roll, Transform & Fly with 0° hard-stop locking).
    * Emergency stop (PWM cut-off) and IMU-assisted auto-leveling.
    * Servo centering, range-of-motion sweep tests, and JSON calibration I/O.
"""

from __future__ import annotations

import json
import logging
import math
import time
from dataclasses import asdict, dataclass
from enum import Enum
from pathlib import Path
from typing import Callable, Dict, List, Mapping, Optional, Tuple

logger = logging.getLogger(__name__)

# Hardware / PWM constants
DEFAULT_PRIMARY_I2C_ADDR: int = 0x40
DEFAULT_SECONDARY_I2C_ADDR: int = 0x41
DEFAULT_I2C_BUS_ID: int = 1
DEFAULT_PWM_FREQUENCY_HZ: int = 50
PWM_RESOLUTION_12BIT: int = 4096
DEFAULT_MIN_PULSE_US: float = 500.0
DEFAULT_MAX_PULSE_US: float = 2500.0
PHYSICAL_SERVO_MIN_DEG: float = 0.0
PHYSICAL_SERVO_MAX_DEG: float = 180.0

# Kinematic safety constants matching the Astra Quad digital twin
DEFAULT_SECTOR_CLAMP_DEG: float = 15.0
DEFAULT_MAX_PITCH_DEG: float = 20.0
DEFAULT_MAX_ROLL_DEG: float = 20.0
DEFAULT_MAX_YAW_DEG: float = 25.0


class LocomotionMode(str, Enum):
    """Supported Astra Quad tri-mode locomotion states."""

    CRAWL = "crawl"
    LOCK_AND_ROLL = "roll"
    TRANSFORM_AND_FLY = "fly"


class GaitType(str, Enum):
    """Hexapod walking gait patterns."""

    TRIPOD = "tripod"
    RIPPLE = "ripple"
    WAVE = "wave"


class JointType(str, Enum):
    """Three articulated joints per hexapod limb."""

    COXA = "coxa"
    FEMUR = "femur"
    TIBIA = "tibia"


class LegID(str, Enum):
    """Identifiers for all six legs (Front/Mid/Rear × Right/Left)."""

    FR = "FR"
    MR = "MR"
    RR = "RR"
    FL = "FL"
    ML = "ML"
    RL = "RL"


JOINT_ORDER: Tuple[JointType, ...] = (
    JointType.COXA,
    JointType.FEMUR,
    JointType.TIBIA,
)

LEG_ORDER: Tuple[LegID, ...] = (
    LegID.FR,
    LegID.MR,
    LegID.RR,
    LegID.FL,
    LegID.ML,
    LegID.RL,
)


@dataclass(frozen=True)
class LegGeometry:
    """Physical link dimensions (in millimeters) for a 3-DOF hexapod leg."""

    coxa_length: float = 42.0
    femur_length: float = 78.0
    tibia_length: float = 96.0
    mount_radius: float = 80.0
    nominal_reach: float = 125.0
    min_reach: float = 25.0


@dataclass(frozen=True)
class LegConfig:
    """Static mounting, gait-group, and PCA9685 channel allocation for a leg."""

    leg_id: LegID
    walk_mount_deg: float
    fly_mount_deg: float
    tripod_group: int
    ripple_group: int
    wave_group: int
    board_index: int
    base_channel: int

    def channel_for_joint(self, joint: JointType) -> int:
        """Return the PCA9685 channel (0-15) assigned to ``joint``."""
        return self.base_channel + JOINT_ORDER.index(joint)


@dataclass
class ServoConfig:
    """Calibration and safety configuration for an individual servo channel."""

    board_index: int
    channel: int
    min_angle: float
    max_angle: float
    neutral_angle: float
    offset_deg: float = 0.0
    inverted: bool = False
    min_pulse_us: float = DEFAULT_MIN_PULSE_US
    max_pulse_us: float = DEFAULT_MAX_PULSE_US


@dataclass
class JointAngles:
    """Joint angles (in degrees) for a single 3-DOF leg."""

    coxa: float
    femur: float
    tibia: float

    def as_dict(self) -> Dict[JointType, float]:
        """Return a mapping of ``JointType`` to angle in degrees."""
        return {
            JointType.COXA: self.coxa,
            JointType.FEMUR: self.femur,
            JointType.TIBIA: self.tibia,
        }

    def copy(self) -> "JointAngles":
        """Return a shallow copy of this ``JointAngles`` instance."""
        return JointAngles(coxa=self.coxa, femur=self.femur, tibia=self.tibia)


@dataclass
class AttitudeAngles:
    """Body orientation angles (in degrees) relative to the ground plane."""

    pitch: float = 0.0
    roll: float = 0.0
    yaw: float = 0.0


@dataclass
class GaitParameters:
    """Runtime walking gait parameters."""

    gait: GaitType = GaitType.TRIPOD
    walking_speed: float = 1.1
    stride_length: float = 42.0
    step_height: float = 28.0
    body_height: float = 85.0


PoseMap = Dict[LegID, JointAngles]
ServoKey = Tuple[LegID, JointType]


def _clamp(value: float, low: float, high: float) -> float:
    """Clamp ``value`` to the inclusive interval ``[low, high]``."""
    return max(low, min(high, value))


def _ease_in_out_cosine(progress: float) -> float:
    """Smooth cosine easing function over normalized time ``[0.0, 1.0]``."""
    t = _clamp(progress, 0.0, 1.0)
    return 0.5 * (1.0 - math.cos(math.pi * t))


def _rotate_vector_rpy(
    x: float,
    y: float,
    z: float,
    pitch_deg: float,
    roll_deg: float,
    yaw_deg: float,
) -> Tuple[float, float, float]:
    """Rotate a 3D body-frame vector by roll (Z), pitch (X), and yaw (Y)."""
    px = math.radians(pitch_deg)
    rz = math.radians(roll_deg)
    yy = math.radians(yaw_deg)

    # Yaw around vertical Y axis
    cy, sy = math.cos(yy), math.sin(yy)
    x1 = x * cy + z * sy
    y1 = y
    z1 = -x * sy + z * cy

    # Pitch around lateral X axis
    cp, sp = math.cos(px), math.sin(px)
    x2 = x1
    y2 = y1 * cp - z1 * sp
    z2 = y1 * sp + z1 * cp

    # Roll around longitudinal Z axis
    cr, sr = math.cos(rz), math.sin(rz)
    x3 = x2 * cr - y2 * sr
    y3 = x2 * sr + y2 * cr
    z3 = z2
    return x3, y3, z3


class PCA9685Board:
    """Abstraction over a single PCA9685 16-channel PWM driver over I2C.

    Attempts to bind ``adafruit_pca9685`` first, falls back to direct register
    writes via ``smbus2`` if available, and transparently switches to an
    in-memory simulation backend when running off-target or when ``simulation``
    is ``True``.
    """

    _MODE1_REG = 0x00
    _PRESCALE_REG = 0xFE
    _LED0_ON_L = 0x06
    _ALL_LED_OFF_H = 0xFD
    _OSC_CLOCK_HZ = 25_000_000.0

    def __init__(
        self,
        address: int,
        bus_id: int = DEFAULT_I2C_BUS_ID,
        frequency_hz: int = DEFAULT_PWM_FREQUENCY_HZ,
        simulation: bool = False,
    ) -> None:
        self.address = address
        self.bus_id = bus_id
        self.frequency_hz = frequency_hz
        self.simulation = simulation
        self.backend: str = "simulation"
        self._driver: object = None
        self._smbus: object = None
        self._channel_ticks: List[int] = [0] * 16
        self._is_sleeping: bool = False
        self._initialize_backend()

    def _initialize_backend(self) -> None:
        """Select and initialize the best available PCA9685 transport."""
        if self.simulation:
            self.backend = "simulation"
            logger.info("PCA9685 0x%02X initialized in simulation mode", self.address)
            return

        if self._try_init_adafruit():
            return

        if self._try_init_smbus():
            return

        self.simulation = True
        self.backend = "simulation"
        logger.warning(
            "I2C drivers unavailable for PCA9685 0x%02X; falling back to simulation",
            self.address,
        )

    def _try_init_adafruit(self) -> bool:
        """Attempt initialization using ``board``, ``busio``, and ``adafruit_pca9685``."""
        try:
            import board  # type: ignore[import-not-found]
            import busio  # type: ignore[import-not-found]
            from adafruit_pca9685 import PCA9685  # type: ignore[import-not-found]

            i2c = busio.I2C(board.SCL, board.SDA)
            pca = PCA9685(i2c, address=self.address)
            pca.frequency = self.frequency_hz
            self._driver = pca
            self.backend = "adafruit_pca9685"
            logger.info("PCA9685 0x%02X initialized via adafruit_pca9685", self.address)
            return True
        except Exception as exc:  # pragma: no cover - hardware dependent
            logger.debug("adafruit_pca9685 unavailable for 0x%02X: %s", self.address, exc)
            return False

    def _try_init_smbus(self) -> bool:
        """Attempt initialization using direct ``smbus2`` register access."""
        try:
            from smbus2 import SMBus  # type: ignore[import-not-found]

            bus = SMBus(self.bus_id)
            bus.write_byte_data(self.address, self._MODE1_REG, 0x00)
            prescale = int(
                round(self._OSC_CLOCK_HZ / (PWM_RESOLUTION_12BIT * self.frequency_hz)) - 1
            )
            old_mode = bus.read_byte_data(self.address, self._MODE1_REG)
            sleep_mode = (old_mode & 0x7F) | 0x10
            bus.write_byte_data(self.address, self._MODE1_REG, sleep_mode)
            bus.write_byte_data(self.address, self._PRESCALE_REG, prescale)
            bus.write_byte_data(self.address, self._MODE1_REG, old_mode)
            time.sleep(0.005)
            bus.write_byte_data(self.address, self._MODE1_REG, old_mode | 0xA1)
            self._smbus = bus
            self.backend = "smbus2"
            logger.info("PCA9685 0x%02X initialized via smbus2", self.address)
            return True
        except Exception as exc:  # pragma: no cover - hardware dependent
            logger.debug("smbus2 unavailable for 0x%02X: %s", self.address, exc)
            return False

    def set_pwm_ticks(self, channel: int, off_tick: int) -> None:
        """Set the 12-bit PWM off-tick ``[0, 4095]`` on ``channel`` ``[0, 15]``."""
        if not 0 <= channel <= 15:
            raise ValueError(f"PCA9685 channel must be in 0..15, got {channel}")
        ticks = int(_clamp(off_tick, 0, PWM_RESOLUTION_12BIT - 1))
        self._channel_ticks[channel] = ticks
        self._is_sleeping = False

        if self.backend == "adafruit_pca9685" and self._driver is not None:
            duty_16 = int((ticks / (PWM_RESOLUTION_12BIT - 1)) * 0xFFFF)
            self._driver.channels[channel].duty_cycle = duty_16  # type: ignore[attr-defined]
        elif self.backend == "smbus2" and self._smbus is not None:
            reg = self._LED0_ON_L + 4 * channel
            self._smbus.write_i2c_block_data(  # type: ignore[attr-defined]
                self.address,
                reg,
                [0x00, 0x00, ticks & 0xFF, (ticks >> 8) & 0x0F],
            )

    def get_pwm_ticks(self, channel: int) -> int:
        """Return the last commanded 12-bit PWM tick value for ``channel``."""
        if not 0 <= channel <= 15:
            raise ValueError(f"PCA9685 channel must be in 0..15, got {channel}")
        return self._channel_ticks[channel]

    def disable_all_outputs(self) -> None:
        """Immediately turn off all 16 PWM outputs on this PCA9685 board."""
        self._channel_ticks = [0] * 16
        self._is_sleeping = True
        if self.backend == "adafruit_pca9685" and self._driver is not None:
            for ch in range(16):
                self._driver.channels[ch].duty_cycle = 0  # type: ignore[attr-defined]
        elif self.backend == "smbus2" and self._smbus is not None:
            self._smbus.write_byte_data(self.address, self._ALL_LED_OFF_H, 0x10)  # type: ignore[attr-defined]

    def close(self) -> None:
        """Disable PWM outputs and release any open I2C handles."""
        self.disable_all_outputs()
        if self.backend == "adafruit_pca9685" and self._driver is not None:
            deinit = getattr(self._driver, "deinit", None)
            if callable(deinit):
                deinit()
            self._driver = None
        if self.backend == "smbus2" and self._smbus is not None:
            close_fn = getattr(self._smbus, "close", None)
            if callable(close_fn):
                close_fn()
            self._smbus = None


class ServoController:
    """Comprehensive 18-DOF servo controller for the Astra Quad hexapod.

    Manages 18 leg servos (6 legs × 3-DOF: coxa, femur, tibia) distributed
    across two PCA9685 PWM drivers:
        * Board 0 (``0x40``): Right-side legs ``FR`` (ch 0-2), ``MR`` (ch 3-5),
          ``RR`` (ch 6-8).
        * Board 1 (``0x41``): Left-side legs ``FL`` (ch 0-2), ``ML`` (ch 3-5),
          ``RL`` (ch 6-8).
    Channels 9-15 on each driver remain free for omni-wheels and nose gimbal.
    """

    def __init__(
        self,
        primary_address: int = DEFAULT_PRIMARY_I2C_ADDR,
        secondary_address: int = DEFAULT_SECONDARY_I2C_ADDR,
        i2c_bus_id: int = DEFAULT_I2C_BUS_ID,
        pwm_frequency: int = DEFAULT_PWM_FREQUENCY_HZ,
        geometry: Optional[LegGeometry] = None,
        servo_configs: Optional[Mapping[ServoKey, ServoConfig]] = None,
        simulation: bool = False,
        calibration_path: Optional[str] = None,
    ) -> None:
        if not 40 <= pwm_frequency <= 330:
            raise ValueError(f"PWM frequency should be 40-330 Hz for servos, got {pwm_frequency}")

        self.pwm_frequency = pwm_frequency
        self.geometry = geometry or LegGeometry()
        self.leg_configs: Dict[LegID, LegConfig] = self._build_default_leg_configs()
        self.servo_configs: Dict[ServoKey, ServoConfig] = (
            dict(servo_configs) if servo_configs is not None else self._build_default_servo_configs()
        )
        self.boards: Tuple[PCA9685Board, PCA9685Board] = (
            PCA9685Board(primary_address, i2c_bus_id, pwm_frequency, simulation=simulation),
            PCA9685Board(secondary_address, i2c_bus_id, pwm_frequency, simulation=simulation),
        )

        self._mode: LocomotionMode = LocomotionMode.CRAWL
        self._gait_params = GaitParameters()
        self._attitude = AttitudeAngles()
        self._gait_phase: float = 0.0
        self._emergency_stopped: bool = False
        self._current_pose: PoseMap = self._build_initial_pose()

        if calibration_path is not None:
            self.load_calibration(calibration_path)

        logger.info(
            "ServoController ready (boards=[0x%02X:%s, 0x%02X:%s], freq=%dHz)",
            primary_address,
            self.boards[0].backend,
            secondary_address,
            self.boards[1].backend,
            pwm_frequency,
        )

    @staticmethod
    def _build_default_leg_configs() -> Dict[LegID, LegConfig]:
        """Build leg mounting angles, gait groups, and board channel mappings."""
        specs = (
            LegConfig(LegID.FR, 48.0, 60.0, 0, 0, 0, board_index=0, base_channel=0),
            LegConfig(LegID.MR, 0.0, 0.0, 1, 1, 1, board_index=0, base_channel=3),
            LegConfig(LegID.RR, -48.0, -60.0, 0, 2, 2, board_index=0, base_channel=6),
            LegConfig(LegID.FL, 132.0, 120.0, 1, 2, 3, board_index=1, base_channel=0),
            LegConfig(LegID.ML, 180.0, 180.0, 0, 0, 4, board_index=1, base_channel=3),
            LegConfig(LegID.RL, -132.0, -120.0, 1, 1, 5, board_index=1, base_channel=6),
        )
        return {cfg.leg_id: cfg for cfg in specs}

    def _build_default_servo_configs(self) -> Dict[ServoKey, ServoConfig]:
        """Create default joint limits and neutral angles for all 18 servos."""
        joint_defaults = {
            JointType.COXA: (-30.0, 30.0, 90.0),
            JointType.FEMUR: (-45.0, 75.0, 90.0),
            JointType.TIBIA: (-145.0, 0.0, 155.0),
        }
        configs: Dict[ServoKey, ServoConfig] = {}
        for leg_id, leg_cfg in self.leg_configs.items():
            for joint, (min_a, max_a, neutral_a) in joint_defaults.items():
                configs[(leg_id, joint)] = ServoConfig(
                    board_index=leg_cfg.board_index,
                    channel=leg_cfg.channel_for_joint(joint),
                    min_angle=min_a,
                    max_angle=max_a,
                    neutral_angle=neutral_a,
                )
        return configs

    def _build_initial_pose(self) -> PoseMap:
        """Compute the initial crawl stance pose without driving hardware yet."""
        return self.compute_crawl_stance_pose()

    @property
    def mode(self) -> LocomotionMode:
        """Return the active locomotion mode."""
        return self._mode

    @property
    def is_emergency_stopped(self) -> bool:
        """Return ``True`` when PWM outputs are locked by an emergency stop."""
        return self._emergency_stopped

    @property
    def gait_parameters(self) -> GaitParameters:
        """Return a copy of the active gait parameters."""
        return GaitParameters(**asdict(self._gait_params))

    @property
    def walking_speed(self) -> float:
        """Return the walking speed multiplier."""
        return self._gait_params.walking_speed

    @walking_speed.setter
    def walking_speed(self, value: float) -> None:
        self._gait_params.walking_speed = _clamp(value, 0.1, 3.0)

    @property
    def stride_length(self) -> float:
        """Return the gait stride length in millimeters."""
        return self._gait_params.stride_length

    @stride_length.setter
    def stride_length(self, value: float) -> None:
        self._gait_params.stride_length = _clamp(value, 5.0, 80.0)

    def _ensure_active(self) -> None:
        """Raise ``RuntimeError`` if the controller is in emergency-stop state."""
        if self._emergency_stopped:
            raise RuntimeError(
                "ServoController is in EMERGENCY STOP state; call clear_emergency_stop() first."
            )

    def angle_to_pulse_us(self, joint_angle_deg: float, config: ServoConfig) -> float:
        """Convert a kinematic joint angle (deg) to a clamped PWM pulse width (µs)."""
        clamped_joint = _clamp(joint_angle_deg, config.min_angle, config.max_angle)
        signed_angle = -clamped_joint if config.inverted else clamped_joint
        physical_deg = config.neutral_angle + signed_angle + config.offset_deg
        physical_deg = _clamp(physical_deg, PHYSICAL_SERVO_MIN_DEG, PHYSICAL_SERVO_MAX_DEG)
        ratio = physical_deg / PHYSICAL_SERVO_MAX_DEG
        return config.min_pulse_us + ratio * (config.max_pulse_us - config.min_pulse_us)

    def pulse_us_to_ticks(self, pulse_us: float) -> int:
        """Convert a pulse width in microseconds to a 12-bit PCA9685 tick value."""
        period_us = 1_000_000.0 / self.pwm_frequency
        ticks = int(round((pulse_us / period_us) * PWM_RESOLUTION_12BIT))
        return int(_clamp(ticks, 0, PWM_RESOLUTION_12BIT - 1))

    def set_channel_angle(
        self,
        board_index: int,
        channel: int,
        physical_angle_deg: float,
        min_pulse_us: float = DEFAULT_MIN_PULSE_US,
        max_pulse_us: float = DEFAULT_MAX_PULSE_US,
    ) -> float:
        """Directly command an arbitrary PCA9685 channel using physical degrees ``[0, 180]``."""
        self._ensure_active()
        if board_index not in (0, 1):
            raise ValueError(f"board_index must be 0 or 1, got {board_index}")
        clamped = _clamp(physical_angle_deg, PHYSICAL_SERVO_MIN_DEG, PHYSICAL_SERVO_MAX_DEG)
        pulse_us = min_pulse_us + (clamped / PHYSICAL_SERVO_MAX_DEG) * (max_pulse_us - min_pulse_us)
        ticks = self.pulse_us_to_ticks(pulse_us)
        self.boards[board_index].set_pwm_ticks(channel, ticks)
        return clamped

    def set_servo_angle(self, leg_id: LegID, joint: JointType, angle_deg: float) -> float:
        """Command a single leg joint servo with min/max limits and calibration trim.

        Returns the clamped kinematic angle in degrees.
        """
        self._ensure_active()
        cfg = self.servo_configs[(leg_id, joint)]
        clamped = _clamp(angle_deg, cfg.min_angle, cfg.max_angle)
        pulse_us = self.angle_to_pulse_us(clamped, cfg)
        ticks = self.pulse_us_to_ticks(pulse_us)
        self.boards[cfg.board_index].set_pwm_ticks(cfg.channel, ticks)

        leg_angles = self._current_pose[leg_id]
        setattr(leg_angles, joint.value, clamped)
        return clamped

    def get_servo_angle(self, leg_id: LegID, joint: JointType) -> float:
        """Return the last commanded kinematic angle (deg) for ``(leg_id, joint)``."""
        return float(getattr(self._current_pose[leg_id], joint.value))

    def get_leg_angles(self, leg_id: LegID) -> JointAngles:
        """Return a copy of the last commanded ``JointAngles`` for ``leg_id``."""
        return self._current_pose[leg_id].copy()

    def get_all_servo_angles(self) -> PoseMap:
        """Return a deep copy of all 18 commanded joint angles."""
        return {leg_id: angles.copy() for leg_id, angles in self._current_pose.items()}

    def set_leg_angles(self, leg_id: LegID, angles: JointAngles) -> JointAngles:
        """Write coxa, femur, and tibia angles for a single leg."""
        coxa = self.set_servo_angle(leg_id, JointType.COXA, angles.coxa)
        femur = self.set_servo_angle(leg_id, JointType.FEMUR, angles.femur)
        tibia = self.set_servo_angle(leg_id, JointType.TIBIA, angles.tibia)
        return JointAngles(coxa=coxa, femur=femur, tibia=tibia)

    def apply_pose(self, pose: Mapping[LegID, JointAngles]) -> PoseMap:
        """Apply a complete or partial pose dictionary to the servos."""
        applied: PoseMap = {}
        for leg_id, angles in pose.items():
            applied[leg_id] = self.set_leg_angles(leg_id, angles)
        return applied

    def solve_leg_ik(
        self,
        x: float,
        y: float,
        z: float,
        max_coxa_deg: float = DEFAULT_SECTOR_CLAMP_DEG,
    ) -> JointAngles:
        """Solve 3-DOF analytical inverse kinematics for a leg in leg-local space.

        Coordinate convention (matching the Astra Quad simulation):
            * ``+x``: radially outward from the coxa mount
            * ``+y``: upward (ground is negative, e.g. ``-body_height``)
            * ``z``: tangential lateral offset
        """
        g = self.geometry
        raw_yaw_deg = math.degrees(math.atan2(-z, max(x, 1e-6)))
        coxa_deg = _clamp(raw_yaw_deg, -max_coxa_deg, max_coxa_deg)

        radial = max(g.min_reach, math.hypot(x, z) - g.coxa_length)
        max_reach = g.femur_length + g.tibia_length - 3.0
        dist = _clamp(math.hypot(radial, y), g.min_reach, max_reach)

        cos_alpha = _clamp(
            (g.femur_length**2 + dist**2 - g.tibia_length**2) / (2.0 * g.femur_length * dist),
            -1.0,
            1.0,
        )
        femur_rad = math.atan2(y, radial) + math.acos(cos_alpha)

        cos_gamma = _clamp(
            (g.femur_length**2 + g.tibia_length**2 - dist**2)
            / (2.0 * g.femur_length * g.tibia_length),
            -1.0,
            1.0,
        )
        tibia_rad = -(math.pi - math.acos(cos_gamma))

        return JointAngles(
            coxa=coxa_deg,
            femur=math.degrees(femur_rad),
            tibia=math.degrees(tibia_rad),
        )

    def solve_leg_fk(self, angles: JointAngles) -> Tuple[float, float, float]:
        """Compute leg-local foot coordinates ``(x, y, z)`` from joint angles."""
        g = self.geometry
        coxa_rad = math.radians(angles.coxa)
        femur_rad = math.radians(angles.femur)
        tibia_abs_rad = femur_rad + math.radians(angles.tibia)

        planar_r = (
            g.coxa_length
            + g.femur_length * math.cos(femur_rad)
            + g.tibia_length * math.cos(tibia_abs_rad)
        )
        y = g.femur_length * math.sin(femur_rad) + g.tibia_length * math.sin(tibia_abs_rad)
        x = planar_r * math.cos(coxa_rad)
        z = -planar_r * math.sin(coxa_rad)
        return x, y, z

    def move_leg_to(self, leg_id: LegID, x: float, y: float, z: float) -> JointAngles:
        """Compute IK for ``(x, y, z)`` in leg-local space and drive ``leg_id``."""
        angles = self.solve_leg_ik(x, y, z)
        return self.set_leg_angles(leg_id, angles)

    def _compute_leg_target_with_attitude(
        self,
        leg_cfg: LegConfig,
        radial_offset: float,
        lift: float,
        tangential_offset: float,
    ) -> JointAngles:
        """Compute IK angles for one leg while compensating for body attitude."""
        mount_rad = math.radians(leg_cfg.walk_mount_deg)
        g = self.geometry
        base_r = g.nominal_reach + radial_offset
        local_y = -self._gait_params.body_height + lift
        local_z = tangential_offset

        # Transform nominal foot point from leg-local into chassis body frame
        body_x = g.mount_radius * math.cos(mount_rad) + (
            base_r * math.cos(mount_rad) - local_z * math.sin(mount_rad)
        )
        body_z = -g.mount_radius * math.sin(mount_rad) - (
            base_r * math.sin(mount_rad) + local_z * math.cos(mount_rad)
        )

        # Apply inverse body rotation so feet remain planted while chassis tilts
        rx, ry, rz = _rotate_vector_rpy(
            body_x,
            local_y,
            body_z,
            -self._attitude.pitch,
            -self._attitude.roll,
            -self._attitude.yaw,
        )

        # Project rotated foot vector back into the leg's mount frame
        dx = rx - g.mount_radius * math.cos(mount_rad)
        dz = rz + g.mount_radius * math.sin(mount_rad)
        leg_x = dx * math.cos(mount_rad) - dz * math.sin(mount_rad)
        leg_z = -(dx * math.sin(mount_rad) + dz * math.cos(mount_rad))
        return self.solve_leg_ik(leg_x, ry, leg_z)

    def set_body_attitude(
        self,
        pitch_deg: float,
        roll_deg: float,
        yaw_deg: float,
        apply_immediately: bool = True,
    ) -> AttitudeAngles:
        """Set 3-axis body attitude (degrees) and optionally update crawl stance."""
        self._attitude = AttitudeAngles(
            pitch=_clamp(pitch_deg, -DEFAULT_MAX_PITCH_DEG, DEFAULT_MAX_PITCH_DEG),
            roll=_clamp(roll_deg, -DEFAULT_MAX_ROLL_DEG, DEFAULT_MAX_ROLL_DEG),
            yaw=_clamp(yaw_deg, -DEFAULT_MAX_YAW_DEG, DEFAULT_MAX_YAW_DEG),
        )
        if apply_immediately and self._mode == LocomotionMode.CRAWL:
            self.apply_pose(self.compute_crawl_stance_pose())
        return self.get_body_attitude()

    def get_body_attitude(self) -> AttitudeAngles:
        """Return a copy of the current body attitude targets."""
        return AttitudeAngles(**asdict(self._attitude))

    def set_gait(self, gait: GaitType) -> None:
        """Select the active walking gait pattern (Tripod, Ripple, or Wave)."""
        self._gait_params.gait = gait
        logger.info("Gait switched to %s", gait.value)

    def set_gait_parameters(
        self,
        walking_speed: Optional[float] = None,
        stride_length: Optional[float] = None,
        step_height: Optional[float] = None,
        body_height: Optional[float] = None,
    ) -> GaitParameters:
        """Update one or more walking gait parameters with range clamping."""
        if walking_speed is not None:
            self.walking_speed = walking_speed
        if stride_length is not None:
            self.stride_length = stride_length
        if step_height is not None:
            self._gait_params.step_height = _clamp(step_height, 5.0, 65.0)
        if body_height is not None:
            self._gait_params.body_height = _clamp(body_height, 45.0, 125.0)
        return self.gait_parameters

    def _gait_group_info(self, leg_cfg: LegConfig, gait: GaitType) -> Tuple[int, int]:
        """Return ``(group_index, total_groups)`` for a leg under ``gait``."""
        if gait == GaitType.TRIPOD:
            return leg_cfg.tripod_group, 2
        if gait == GaitType.RIPPLE:
            return leg_cfg.ripple_group, 3
        return leg_cfg.wave_group, 6

    def compute_gait_leg_offset(
        self,
        leg_cfg: LegConfig,
        phase_rad: float,
        gait: Optional[GaitType] = None,
        forward: float = 1.0,
        strafe: float = 0.0,
        turn: float = 0.0,
    ) -> Tuple[float, float, float]:
        """Compute ``(radial_offset, lift, tangential_offset)`` for one leg at ``phase_rad``."""
        active_gait = gait or self._gait_params.gait
        group_idx, group_count = self._gait_group_info(leg_cfg, active_gait)
        leg_phase = (phase_rad + (group_idx / group_count) * 2.0 * math.pi) % (2.0 * math.pi)

        in_swing = leg_phase < math.pi
        u = leg_phase / math.pi if in_swing else (leg_phase - math.pi) / math.pi
        stride = (u - 0.5 if in_swing else 0.5 - u) * self._gait_params.stride_length
        lift = math.sin(u * math.pi) * self._gait_params.step_height if in_swing else 0.0

        mount_rad = math.radians(leg_cfg.walk_mount_deg)
        rx, rz = math.cos(mount_rad), -math.sin(mount_rad)
        tx, tz = -math.sin(mount_rad), -math.cos(mount_rad)
        vx, vz = _clamp(strafe, -1.0, 1.0), -_clamp(forward, -1.0, 1.0)

        radial_offset = (vx * rx + vz * rz) * stride
        tangential_offset = (vx * tx + vz * tz) * stride + _clamp(turn, -1.0, 1.0) * stride * 0.7
        return radial_offset, lift, tangential_offset

    def generate_gait_step(
        self,
        phase_rad: float,
        forward: float = 1.0,
        strafe: float = 0.0,
        turn: float = 0.0,
        gait: Optional[GaitType] = None,
    ) -> PoseMap:
        """Generate a full 18-DOF target pose for a given gait phase and velocity vector."""
        moving = math.hypot(forward, strafe) > 0.05 or abs(turn) > 0.05
        pose: PoseMap = {}
        for leg_id, leg_cfg in self.leg_configs.items():
            if moving:
                rad_off, lift, tan_off = self.compute_gait_leg_offset(
                    leg_cfg, phase_rad, gait=gait, forward=forward, strafe=strafe, turn=turn
                )
            else:
                rad_off, lift, tan_off = 0.0, 0.0, 0.0
            pose[leg_id] = self._compute_leg_target_with_attitude(
                leg_cfg, rad_off, lift, tan_off
            )
        return pose

    def step_walk(
        self,
        dt: float,
        forward: float = 1.0,
        strafe: float = 0.0,
        turn: float = 0.0,
    ) -> PoseMap:
        """Advance the walking gait by ``dt`` seconds and command all 18 servos."""
        self._ensure_active()
        if self._mode != LocomotionMode.CRAWL:
            raise RuntimeError(
                f"step_walk() requires CRAWL mode, current mode is {self._mode.value}"
            )
        moving = math.hypot(forward, strafe) > 0.05 or abs(turn) > 0.05
        if moving and dt > 0.0:
            self._gait_phase = (
                self._gait_phase + dt * 5.2 * self._gait_params.walking_speed
            ) % (2.0 * math.pi)
        pose = self.generate_gait_step(self._gait_phase, forward=forward, strafe=strafe, turn=turn)
        return self.apply_pose(pose)

    def interpolate_pose(
        self,
        start_pose: Mapping[LegID, JointAngles],
        target_pose: Mapping[LegID, JointAngles],
        alpha: float,
        use_easing: bool = True,
    ) -> PoseMap:
        """Interpolate between ``start_pose`` and ``target_pose`` at ``alpha`` in ``[0, 1]``."""
        t = _ease_in_out_cosine(alpha) if use_easing else _clamp(alpha, 0.0, 1.0)
        blended: PoseMap = {}
        for leg_id in LEG_ORDER:
            src = start_pose.get(leg_id, self._current_pose[leg_id])
            dst = target_pose.get(leg_id, src)
            blended[leg_id] = JointAngles(
                coxa=src.coxa + (dst.coxa - src.coxa) * t,
                femur=src.femur + (dst.femur - src.femur) * t,
                tibia=src.tibia + (dst.tibia - src.tibia) * t,
            )
        return blended

    def smooth_move_to_pose(
        self,
        target_pose: Mapping[LegID, JointAngles],
        duration_s: float = 0.6,
        rate_hz: float = 50.0,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> PoseMap:
        """Smoothly interpolate all 18 servos from current pose to ``target_pose``."""
        self._ensure_active()
        start_pose = self.get_all_servo_angles()
        steps = max(1, int(round(max(duration_s, 0.0) * max(rate_hz, 1.0))))
        step_dt = duration_s / steps if duration_s > 0.0 else 0.0

        for step in range(1, steps + 1):
            self._ensure_active()
            alpha = step / steps
            frame = self.interpolate_pose(start_pose, target_pose, alpha, use_easing=True)
            self.apply_pose(frame)
            if step < steps and step_dt > 0.0:
                sleep_fn(step_dt)
        return self.get_all_servo_angles()

    def compute_crawl_stance_pose(self, body_height: Optional[float] = None) -> PoseMap:
        """Compute the nominal 18-DOF crawl stance pose for the current attitude."""
        if body_height is not None:
            self._gait_params.body_height = _clamp(body_height, 45.0, 125.0)
        return {
            leg_id: self._compute_leg_target_with_attitude(leg_cfg, 0.0, 0.0, 0.0)
            for leg_id, leg_cfg in self.leg_configs.items()
        }

    def compute_roll_lock_pose(self) -> PoseMap:
        """Compute the low-CG Lock & Roll pose planting the 6 omni-wheels."""
        roll_angles = JointAngles(coxa=0.0, femur=9.2, tibia=-99.0)
        return {leg_id: roll_angles.copy() for leg_id in LEG_ORDER}

    def compute_fly_spread_pose(self) -> PoseMap:
        """Compute the Transform & Fly hexacopter pose (60° star, 0° hard-stop)."""
        pose: PoseMap = {}
        for leg_id, leg_cfg in self.leg_configs.items():
            coxa_delta = leg_cfg.fly_mount_deg - leg_cfg.walk_mount_deg
            pose[leg_id] = JointAngles(coxa=coxa_delta, femur=0.0, tibia=-87.0)
        return pose

    def pose_crawl_stance(
        self,
        body_height: Optional[float] = None,
        smooth: bool = True,
        duration_s: float = 0.6,
    ) -> PoseMap:
        """Transition legs into the neutral Crawl stance pose."""
        pose = self.compute_crawl_stance_pose(body_height=body_height)
        self._mode = LocomotionMode.CRAWL
        return self.smooth_move_to_pose(pose, duration_s) if smooth else self.apply_pose(pose)

    def pose_roll_lock(self, smooth: bool = True, duration_s: float = 0.6) -> PoseMap:
        """Transition legs into Lock & Roll low-CG omni-wheel stance."""
        pose = self.compute_roll_lock_pose()
        self._mode = LocomotionMode.LOCK_AND_ROLL
        return self.smooth_move_to_pose(pose, duration_s) if smooth else self.apply_pose(pose)

    def pose_fly_spread(self, smooth: bool = True, duration_s: float = 0.8) -> PoseMap:
        """Safely morph legs into the 60° hexacopter star with 0° femur hard-stops.

        Sequencing spreads coxa joints first before leveling femurs against the
        mechanical 0° thrust hard-stops and tucking tibias as landing skids.
        """
        self._ensure_active()
        fly_pose = self.compute_fly_spread_pose()
        self._mode = LocomotionMode.TRANSFORM_AND_FLY
        if not smooth:
            return self.apply_pose(fly_pose)

        stage1 = self.get_all_servo_angles()
        for leg_id in LEG_ORDER:
            stage1[leg_id].coxa = fly_pose[leg_id].coxa
        self.smooth_move_to_pose(stage1, duration_s=duration_s * 0.45)
        return self.smooth_move_to_pose(fly_pose, duration_s=duration_s * 0.55)

    def set_mode(
        self,
        mode: LocomotionMode,
        smooth: bool = True,
        duration_s: float = 0.7,
    ) -> PoseMap:
        """Switch between Crawl, Lock & Roll, and Transform & Fly modes safely."""
        self._ensure_active()
        prev_mode = self._mode
        if prev_mode == LocomotionMode.TRANSFORM_AND_FLY and mode != LocomotionMode.TRANSFORM_AND_FLY:
            # Unlock 0° femur hard-stops slightly before folding coxa back inward
            pre_unlock = self.get_all_servo_angles()
            for leg_id in LEG_ORDER:
                pre_unlock[leg_id].femur = 12.0
            if smooth:
                self.smooth_move_to_pose(pre_unlock, duration_s=duration_s * 0.35)
            else:
                self.apply_pose(pre_unlock)

        if mode == LocomotionMode.CRAWL:
            return self.pose_crawl_stance(smooth=smooth, duration_s=duration_s)
        if mode == LocomotionMode.LOCK_AND_ROLL:
            return self.pose_roll_lock(smooth=smooth, duration_s=duration_s)
        return self.pose_fly_spread(smooth=smooth, duration_s=duration_s)

    def emergency_stop(self) -> None:
        """Immediately cut all PWM outputs on both PCA9685 boards and lock motion."""
        for board in self.boards:
            board.disable_all_outputs()
        self._emergency_stopped = True
        logger.critical("EMERGENCY STOP engaged: all 32 PCA9685 PWM channels disabled")

    def clear_emergency_stop(self) -> None:
        """Clear the emergency-stop interlock without automatically moving servos."""
        self._emergency_stopped = False
        logger.warning("Emergency stop cleared; servo outputs re-enabled")

    def auto_level(
        self,
        imu_pitch_deg: float = 0.0,
        imu_roll_deg: float = 0.0,
        smooth: bool = True,
        duration_s: float = 0.4,
    ) -> AttitudeAngles:
        """Level the chassis by clearing yaw and compensating measured IMU tilt."""
        self._ensure_active()
        target_pitch = _clamp(-imu_pitch_deg, -DEFAULT_MAX_PITCH_DEG, DEFAULT_MAX_PITCH_DEG)
        target_roll = _clamp(-imu_roll_deg, -DEFAULT_MAX_ROLL_DEG, DEFAULT_MAX_ROLL_DEG)
        self._attitude = AttitudeAngles(pitch=target_pitch, roll=target_roll, yaw=0.0)

        if self._mode == LocomotionMode.CRAWL:
            pose = self.compute_crawl_stance_pose()
            if smooth:
                self.smooth_move_to_pose(pose, duration_s=duration_s)
            else:
                self.apply_pose(pose)
        logger.info(
            "Auto-level applied (pitch=%.2f°, roll=%.2f°, yaw=0.00°)",
            target_pitch,
            target_roll,
        )
        return self.get_body_attitude()

    def calibrate_servo(
        self,
        leg_id: LegID,
        joint: JointType,
        offset_deg: float,
        apply_immediately: bool = True,
    ) -> float:
        """Set and clamp a per-servo calibration trim offset in ``[-25°, +25°]``."""
        clamped_offset = _clamp(offset_deg, -25.0, 25.0)
        cfg = self.servo_configs[(leg_id, joint)]
        cfg.offset_deg = clamped_offset
        if apply_immediately and not self._emergency_stopped:
            self.set_servo_angle(leg_id, joint, self.get_servo_angle(leg_id, joint))
        logger.info(
            "Calibrated %s.%s offset to %.2f°", leg_id.value, joint.value, clamped_offset
        )
        return clamped_offset

    def calibrate_center_all(self, smooth: bool = True, duration_s: float = 0.5) -> PoseMap:
        """Drive every joint to kinematic 0° (except tibia -90° bench neutral) for alignment."""
        center_pose = {
            leg_id: JointAngles(coxa=0.0, femur=0.0, tibia=-90.0) for leg_id in LEG_ORDER
        }
        return (
            self.smooth_move_to_pose(center_pose, duration_s=duration_s)
            if smooth
            else self.apply_pose(center_pose)
        )

    def sweep_test_servo(
        self,
        leg_id: LegID,
        joint: JointType,
        step_deg: float = 10.0,
        dwell_s: float = 0.04,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> List[float]:
        """Sweep a single servo through its configured ``[min_angle, max_angle]`` range."""
        self._ensure_active()
        cfg = self.servo_configs[(leg_id, joint)]
        original = self.get_servo_angle(leg_id, joint)
        step = max(1.0, abs(step_deg))

        visited: List[float] = []
        angle = cfg.min_angle
        while angle <= cfg.max_angle:
            visited.append(self.set_servo_angle(leg_id, joint, angle))
            sleep_fn(dwell_s)
            angle += step
        if not visited or visited[-1] < cfg.max_angle:
            visited.append(self.set_servo_angle(leg_id, joint, cfg.max_angle))
            sleep_fn(dwell_s)

        self.set_servo_angle(leg_id, joint, original)
        return visited

    def save_calibration(self, filepath: str) -> Path:
        """Persist per-servo calibration offsets and inversion flags to JSON."""
        path = Path(filepath)
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            f"{leg_id.value}.{joint.value}": {
                "offset_deg": cfg.offset_deg,
                "inverted": cfg.inverted,
                "min_angle": cfg.min_angle,
                "max_angle": cfg.max_angle,
                "neutral_angle": cfg.neutral_angle,
            }
            for (leg_id, joint), cfg in self.servo_configs.items()
        }
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        logger.info("Saved servo calibration to %s", path)
        return path

    def load_calibration(self, filepath: str) -> int:
        """Load per-servo calibration offsets from JSON; returns updated servo count."""
        path = Path(filepath)
        data = json.loads(path.read_text(encoding="utf-8"))
        updated = 0
        for key, entry in data.items():
            leg_str, joint_str = key.split(".", maxsplit=1)
            servo_key = (LegID(leg_str), JointType(joint_str))
            if servo_key not in self.servo_configs:
                continue
            cfg = self.servo_configs[servo_key]
            cfg.offset_deg = _clamp(float(entry.get("offset_deg", cfg.offset_deg)), -25.0, 25.0)
            cfg.inverted = bool(entry.get("inverted", cfg.inverted))
            cfg.min_angle = float(entry.get("min_angle", cfg.min_angle))
            cfg.max_angle = float(entry.get("max_angle", cfg.max_angle))
            cfg.neutral_angle = float(entry.get("neutral_angle", cfg.neutral_angle))
            updated += 1
        logger.info("Loaded calibration for %d servos from %s", updated, path)
        return updated

    def close(self) -> None:
        """Safely disable all PWM channels and close both PCA9685 boards."""
        for board in self.boards:
            board.close()
        logger.info("ServoController closed cleanly")

    def __enter__(self) -> "ServoController":
        return self

    def __exit__(self, exc_type: object, exc_val: object, exc_tb: object) -> None:
        self.close()


def create_servo_controller(
    simulation: bool = False,
    calibration_path: Optional[str] = None,
) -> ServoController:
    """Factory helper returning a configured ``ServoController`` instance."""
    return ServoController(simulation=simulation, calibration_path=calibration_path)


__all__: List[str] = [
    "AttitudeAngles",
    "DEFAULT_I2C_BUS_ID",
    "DEFAULT_PRIMARY_I2C_ADDR",
    "DEFAULT_PWM_FREQUENCY_HZ",
    "DEFAULT_SECONDARY_I2C_ADDR",
    "GaitParameters",
    "GaitType",
    "JOINT_ORDER",
    "JointAngles",
    "JointType",
    "LEG_ORDER",
    "LegConfig",
    "LegGeometry",
    "LegID",
    "LocomotionMode",
    "PCA9685Board",
    "PoseMap",
    "ServoConfig",
    "ServoController",
    "ServoKey",
    "create_servo_controller",
]
