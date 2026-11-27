"""Configuration module for the Astra Quad Tri-Mode Morphing Robot.

Centralizes all Raspberry Pi 4B hardware pinouts (BCM), I2C bus addresses,
PCA9685 servo channel mappings, joint limits, propulsion parameters,
sensor thresholds, communication links (LoRa, STM32 F405, Wi-Fi), and
locomotion mode settings (CRAWL, ROLL, FLY).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, Tuple


class RobotMode(str, Enum):
    """Supported Astra Quad locomotion and morphing states."""

    CRAWL = "CRAWL"
    ROLL = "ROLL"
    FLY = "FLY"


class GaitType(str, Enum):
    """Supported hexapod walking gait patterns for CRAWL mode."""

    TRIPOD = "TRIPOD"
    RIPPLE = "RIPPLE"
    WAVE = "WAVE"


# ---------------------------------------------------------------------------
# System & Control Loop Timing
# ---------------------------------------------------------------------------
ROBOT_NAME: str = "Astra Quad"
ROBOT_VERSION: str = "1.0.0"
CONTROL_LOOP_HZ: float = 50.0
TELEMETRY_HZ: float = 5.0
WATCHDOG_TIMEOUT_S: float = 1.5
LOW_BATTERY_WARN_V: float = 14.4   # 4S warning threshold (adjust for 6S: 21.6V)
LOW_BATTERY_CRIT_V: float = 13.6   # 4S critical landing/shutdown threshold


# ---------------------------------------------------------------------------
# Raspberry Pi GPIO Pin Assignments (BCM Numbering)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class GPIOPins:
    """BCM GPIO pin assignments for Raspberry Pi 4B peripherals."""

    # 4x HC-SR04 Ultrasonic Proximity Pods (Trigger, Echo)
    ULTRASONIC_FRONT_TRIG: int = 5
    ULTRASONIC_FRONT_ECHO: int = 6
    ULTRASONIC_REAR_TRIG: int = 12
    ULTRASONIC_REAR_ECHO: int = 13
    ULTRASONIC_LEFT_TRIG: int = 16
    ULTRASONIC_LEFT_ECHO: int = 19
    ULTRASONIC_RIGHT_TRIG: int = 20
    ULTRASONIC_RIGHT_ECHO: int = 21

    # Ebyte E22 LoRa Transceiver Mode & Status Pins
    LORA_M0: int = 17
    LORA_M1: int = 27
    LORA_AUX: int = 22

    # Safety, Lighting & Alert Indicators
    ESTOP_INPUT: int = 4           # Active-low emergency stop / kill switch
    LED_HEADLIGHT_PWM: int = 18    # Hardware PWM0 for nose gimbal headlights
    SURVIVOR_STROBE_PIN: int = 23  # High-intensity rescue beacon strobe
    STATUS_BUZZER_PIN: int = 24    # Piezo hazard / mode transition buzzer
    HEARTBEAT_LED_PIN: int = 25    # Companion computer alive indicator
    HARDSTOP_SWITCH_PIN: int = 26  # Hall/limit sense confirming 0-deg hard-stop


GPIO = GPIOPins()

ULTRASONIC_PINS: Dict[str, Tuple[int, int]] = {
    "front": (GPIO.ULTRASONIC_FRONT_TRIG, GPIO.ULTRASONIC_FRONT_ECHO),
    "rear": (GPIO.ULTRASONIC_REAR_TRIG, GPIO.ULTRASONIC_REAR_ECHO),
    "left": (GPIO.ULTRASONIC_LEFT_TRIG, GPIO.ULTRASONIC_LEFT_ECHO),
    "right": (GPIO.ULTRASONIC_RIGHT_TRIG, GPIO.ULTRASONIC_RIGHT_ECHO),
}


# ---------------------------------------------------------------------------
# I2C Bus & Device Addresses
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class I2CConfig:
    """I2C bus settings and device addresses on Raspberry Pi bus 1."""

    BUS_ID: int = 1
    BUS_FREQUENCY_HZ: int = 400_000

    # Dual 16-channel 12-bit PWM drivers (18 leg servos + wheels + gimbal)
    PCA9685_LEFT_ADDR: int = 0x40   # Legs L1, L2, L3 + Front/Left omni-wheels
    PCA9685_RIGHT_ADDR: int = 0x41  # Legs R1, R2, R3 + Rear/Right omni-wheels + Gimbal

    # Onboard Sensors over I2C
    GAS_ADC_ADDR: int = 0x48        # ADS1115 16-bit ADC for CH4/CO/H2S/O2 array
    IMU_ADDR: int = 0x68            # 6/9-axis IMU (MPU6050 / BNO085 fallback)
    POWER_MONITOR_ADDR: int = 0x44  # INA226 / INA219 voltage & current sensor
    BAROMETER_ADDR: int = 0x76      # BMP280 / BME280 ambient pressure & temp


I2C = I2CConfig()


# ---------------------------------------------------------------------------
# Servo & Leg Kinematics Configuration (18-DOF + 2-DOF Gimbal)
# ---------------------------------------------------------------------------
LEG_NAMES: Tuple[str, ...] = ("FL", "ML", "RL", "FR", "MR", "RR")
JOINT_NAMES: Tuple[str, ...] = ("coxa", "femur", "tibia")


@dataclass(frozen=True)
class JointLimit:
    """Angle constraints and home posture (degrees) for a servo joint."""

    min_deg: float
    max_deg: float
    home_deg: float
    inverted: bool = False


@dataclass(frozen=True)
class ServoConfig:
    """PCA9685 PWM parameters, joint limits, and channel mapping."""

    PWM_FREQ_HZ: int = 50
    MIN_PULSE_US: int = 500
    MAX_PULSE_US: int = 2500
    ACTUATION_RANGE_DEG: int = 180
    RADIAL_SECTOR_CLAMP_DEG: float = 15.0  # +/-15 deg prevents leg collisions
    SLEW_RATE_DEG_PER_S: float = 240.0

    # Link lengths in millimeters (match 6061 Aluminum / PETG-CF space-frame)
    COXA_LENGTH_MM: float = 52.0
    FEMUR_LENGTH_MM: float = 115.0
    TIBIA_LENGTH_MM: float = 148.0

    # Joint limits (degrees)
    LIMITS: Dict[str, JointLimit] = field(
        default_factory=lambda: {
            "coxa": JointLimit(min_deg=45.0, max_deg=135.0, home_deg=90.0),
            "femur": JointLimit(min_deg=15.0, max_deg=165.0, home_deg=90.0),
            "tibia": JointLimit(min_deg=10.0, max_deg=170.0, home_deg=110.0),
            "gimbal_yaw": JointLimit(min_deg=30.0, max_deg=150.0, home_deg=90.0),
            "gimbal_pitch": JointLimit(min_deg=45.0, max_deg=135.0, home_deg=90.0),
        }
    )

    # Mapping: leg -> joint -> (pca_board_index [0=left, 1=right], channel)
    LEG_CHANNEL_MAP: Dict[str, Dict[str, Tuple[int, int]]] = field(
        default_factory=lambda: {
            "FL": {"coxa": (0, 0), "femur": (0, 1), "tibia": (0, 2)},
            "ML": {"coxa": (0, 3), "femur": (0, 4), "tibia": (0, 5)},
            "RL": {"coxa": (0, 6), "femur": (0, 7), "tibia": (0, 8)},
            "FR": {"coxa": (1, 0), "femur": (1, 1), "tibia": (1, 2)},
            "MR": {"coxa": (1, 3), "femur": (1, 4), "tibia": (1, 5)},
            "RR": {"coxa": (1, 6), "femur": (1, 7), "tibia": (1, 8)},
        }
    )

    GIMBAL_YAW_CHANNEL: Tuple[int, int] = (1, 12)
    GIMBAL_PITCH_CHANNEL: Tuple[int, int] = (1, 13)


SERVOS = ServoConfig()


# ---------------------------------------------------------------------------
# Motor Configuration (Omni-Wheels & Hexacopter Brushless Propulsion)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class MotorConfig:
    """Configuration for 6x omni-wheel drives and 6x flight motors."""

    # Omni-wheel PWM channels on PCA9685 boards: leg -> (board_idx, channel)
    OMNI_WHEEL_CHANNELS: Dict[str, Tuple[int, int]] = field(
        default_factory=lambda: {
            "FL": (0, 9),
            "ML": (0, 10),
            "RL": (0, 11),
            "FR": (1, 9),
            "MR": (1, 10),
            "RR": (1, 11),
        }
    )
    OMNI_NEUTRAL_PULSE_US: int = 1500
    OMNI_MIN_PULSE_US: int = 1100
    OMNI_MAX_PULSE_US: int = 1900
    OMNI_MAX_SPEED_MPS: float = 1.8

    # Hexacopter Brushless Motors (driven by STM32 F405 via DShot600)
    FLIGHT_MOTOR_KV: int = 1250          # Recommended 2809 1250KV (6S, 7" props)
    PROP_DIAMETER_IN: float = 7.0
    MIN_ARM_RADIUS_MM: float = 223.9     # Center-to-motor for 7" prop clearance
    MIN_SAFE_TUNNEL_WIDTH_M: float = 1.23
    FLIGHT_MOTOR_DIRECTIONS: Dict[str, str] = field(
        default_factory=lambda: {
            "FL": "CW",
            "ML": "CCW",
            "RL": "CW",
            "FR": "CCW",
            "MR": "CW",
            "RR": "CCW",
        }
    )
    DSHOT_IDLE_THROTTLE: float = 0.05
    DSHOT_HOVER_THROTTLE: float = 0.48
    DSHOT_MAX_THROTTLE: float = 0.85


MOTORS = MotorConfig()


# ---------------------------------------------------------------------------
# Sensor Suite Parameters
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class SensorConfig:
    """Thresholds, ports, and sampling settings for all rescue sensors."""

    # Slamtec RPLidar A1M8 (360-deg LiDAR SLAM)
    LIDAR_PORT: str = "/dev/ttyUSB0"
    LIDAR_BAUD: int = 115200
    LIDAR_MIN_RANGE_M: float = 0.15
    LIDAR_MAX_RANGE_M: float = 12.0
    LIDAR_OBSTACLE_STOP_M: float = 0.65
    LIDAR_RUBBLE_VARIANCE_THRESHOLD: float = 0.18

    # Intel RealSense D435i RGB-D Camera
    REALSENSE_WIDTH: int = 640
    REALSENSE_HEIGHT: int = 480
    REALSENSE_FPS: int = 30
    PIT_DROPOFF_DEPTH_M: float = 1.45    # Floor depth drop indicating flooded pit
    OVERHEAD_CLEARANCE_MIN_M: float = 1.10

    # TI IWR1443 60 GHz mmWave Human Presence Radar
    MMWAVE_CONFIG_PORT: str = "/dev/ttyACM0"
    MMWAVE_DATA_PORT: str = "/dev/ttyACM1"
    MMWAVE_BAUD: int = 115200
    MMWAVE_MAX_RANGE_M: float = 8.0
    MMWAVE_MIN_CONFIDENCE: float = 0.70

    # Nose Gimbal Camera (Optical RGB + Ironbow IR Thermal)
    CAMERA_DEVICE_INDEX: int = 0
    THERMAL_DEVICE_INDEX: int = 2
    CAMERA_WIDTH: int = 640
    CAMERA_HEIGHT: int = 480
    SURVIVOR_TEMP_MIN_C: float = 31.0
    SURVIVOR_TEMP_MAX_C: float = 40.5

    # 4x HC-SR04 Ultrasonic Proximity Pods
    ULTRASONIC_TIMEOUT_S: float = 0.03
    ULTRASONIC_WARN_M: float = 1.50
    ULTRASONIC_CRITICAL_M: float = 0.55

    # Multi-Gas Hazard Array Thresholds (Mine Safety Limits)
    GAS_CH4_WARN_LEL_PCT: float = 1.0    # Methane alarm (% LEL)
    GAS_CH4_CRIT_LEL_PCT: float = 2.5
    GAS_CO_WARN_PPM: float = 25.0        # Carbon Monoxide TWA alarm
    GAS_CO_CRIT_PPM: float = 100.0
    GAS_H2S_WARN_PPM: float = 10.0       # Hydrogen Sulfide alarm
    GAS_H2S_CRIT_PPM: float = 20.0
    GAS_O2_MIN_PCT: float = 19.5         # Oxygen deficiency threshold


SENSORS = SensorConfig()


# ---------------------------------------------------------------------------
# Communication Settings (STM32 Flight Controller, LoRa, Wi-Fi Dashboard)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class CommConfig:
    """Serial, RF, and network communication parameters."""

    # STM32 F405 Flight Controller (Betaflight / INAV via MAVLink/MSP)
    STM32_PORT: str = "/dev/ttyAMA0"
    STM32_BAUD: int = 115200
    STM32_PROTOCOL: str = "MAVLINK"
    STM32_HEARTBEAT_HZ: float = 2.0

    # Ebyte E22 LoRa Long-Range Subterranean Telemetry
    LORA_PORT: str = "/dev/ttyAMA2"
    LORA_BAUD: int = 115200
    LORA_FREQ_MHZ: float = 433.0
    LORA_CHANNEL: int = 23
    LORA_AIR_RATE_BPS: int = 2400
    LORA_TX_POWER_DBM: int = 22
    LORA_TARGET_ADDRESS: int = 0x0001

    # Wi-Fi / Flask Web Dashboard
    DASHBOARD_ENABLED: bool = True
    DASHBOARD_HOST: str = "0.0.0.0"
    DASHBOARD_PORT: int = 5000
    DASHBOARD_DEBUG: bool = False


COMMS = CommConfig()


# ---------------------------------------------------------------------------
# Mode-Specific Locomotion & Morphing Parameters
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class CrawlModeParams:
    """Parameters for 18-DOF IK crawling over rubble and inclines."""

    default_gait: GaitType = GaitType.TRIPOD
    body_height_m: float = 0.85
    min_body_height_m: float = 0.55
    max_body_height_m: float = 1.15
    step_length_mm: float = 75.0
    step_height_mm: float = 45.0
    gait_cycle_s: float = 1.2
    max_pitch_deg: float = 15.0
    max_roll_deg: float = 15.0
    max_yaw_deg: float = 20.0


@dataclass(frozen=True)
class RollModeParams:
    """Parameters for 6-wheel omnidirectional Lock & Roll traversal."""

    coxa_neutral_deg: float = 90.0
    femur_low_cg_deg: float = 99.0       # +9 deg low-CG stance
    tibia_vertical_tuck_deg: float = 165.0
    cruise_speed_norm: float = 0.65
    strafe_gain: float = 0.80
    yaw_gain: float = 0.75


@dataclass(frozen=True)
class FlyModeParams:
    """Parameters for Transform & Fly hexacopter operation."""

    # Coxa joints spread to symmetric 60-deg hex-star geometry
    hex_star_coxa_angles: Dict[str, float] = field(
        default_factory=lambda: {
            "FL": 60.0,
            "ML": 90.0,
            "RL": 120.0,
            "FR": 120.0,
            "MR": 90.0,
            "RR": 60.0,
        }
    )
    femur_hard_stop_deg: float = 90.0    # 0-deg horizontal thrust hard-stop
    tibia_landing_skid_deg: float = 145.0
    morph_settle_time_s: float = 1.2
    spool_up_time_s: float = 1.5
    max_altitude_m: float = 4.5
    target_hover_altitude_m: float = 1.4
    touchdown_ultrasonic_m: float = 0.25


CRAWL_PARAMS = CrawlModeParams()
ROLL_PARAMS = RollModeParams()
FLY_PARAMS = FlyModeParams()


@dataclass(frozen=True)
class RobotConfig:
    """Top-level immutable configuration bundle for Astra Quad."""

    robot_name: str = ROBOT_NAME
    version: str = ROBOT_VERSION
    loop_hz: float = CONTROL_LOOP_HZ
    telemetry_hz: float = TELEMETRY_HZ
    gpio: GPIOPins = GPIO
    i2c: I2CConfig = I2C
    servos: ServoConfig = field(default_factory=ServoConfig)
    motors: MotorConfig = field(default_factory=MotorConfig)
    sensors: SensorConfig = field(default_factory=SensorConfig)
    comms: CommConfig = field(default_factory=CommConfig)
    crawl: CrawlModeParams = field(default_factory=CrawlModeParams)
    roll: RollModeParams = field(default_factory=RollModeParams)
    fly: FlyModeParams = field(default_factory=FlyModeParams)


DEFAULT_CONFIG = RobotConfig()
