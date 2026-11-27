"""
Autonomous Navigator — High-level state machine for Astra Quad.

Manages mode selection (CRAWL / ROLL / FLY), obstacle avoidance,
search-and-rescue patterns, survivor approach, gas response, and
battery management.

States:
  IDLE            — powered on, awaiting commands
  EXPLORING       — systematic area exploration
  AVOIDING        — reactive obstacle avoidance manoeuvre
  MORPHING        — transitioning between locomotion modes
  SEARCHING       — SAR grid/spiral search pattern
  APPROACHING     — moving toward detected survivor
  HOVERING        — aerial station-keeping above target
  LANDING         — controlled descent / mode switch to ground
  EMERGENCY       — gas hazard / low battery / failsafe
"""
from __future__ import annotations

import enum
import logging
import math
import time
from dataclasses import dataclass
from typing import Optional

from esp32_bridge import ESP32SerialBridge, MODE_CRAWL, MODE_ROLL, MODE_FLY
from flight_manager import FlightManager, FlightState
from gait_controller import GaitController, GaitType, angles_to_tuple_list
from sensor_fusion import (
    SensorFusion,
    SensorState,
    TerrainType,
    GasHazard,
)

logger = logging.getLogger(__name__)


class NavState(enum.Enum):
    IDLE            = "idle"
    EXPLORING       = "exploring"
    AVOIDING        = "avoiding"
    MORPHING        = "morphing"
    SEARCHING       = "searching"
    APPROACHING     = "approaching"
    HOVERING        = "hovering"
    LANDING         = "landing"
    EMERGENCY       = "emergency"


class LocoMode(enum.Enum):
    CRAWL = 0
    ROLL  = 1
    FLY   = 2


# ── Tunable thresholds ──────────────────────────────────────────────────────
OBSTACLE_FRONT_CM    = 40
OBSTACLE_SIDE_CM     = 25
BATTERY_LOW_MV       = 11_000     # 3S LiPo ≈ 3.67 V/cell
BATTERY_CRITICAL_MV  = 10_200     # 3.4 V/cell — must land
APPROACH_DIST_M      = 0.6
SEARCH_GRID_STEP_MM  = 500.0
MORPH_SETTLE_S       = 2.0
WALL_FOLLOW_DIST_CM  = 35


@dataclass
class NavCommand:
    """Velocity command to be executed by the locomotion layer."""
    vx: float = 0.0           # mm/s forward
    vy: float = 0.0           # mm/s lateral
    yaw_rate: float = 0.0     # deg/s
    wheel_speeds: Optional[list[float]] = None  # for ROLL mode (% per wheel)


class AutonomousNavigator:
    """State-machine controller for autonomous Astra Quad operation.

    Parameters
    ----------
    bridge : ESP32SerialBridge
    gait : GaitController
    flight : FlightManager
    sensors : SensorFusion
    """

    def __init__(
        self,
        bridge: ESP32SerialBridge,
        gait: GaitController,
        flight: FlightManager,
        sensors: SensorFusion,
    ) -> None:
        self.bridge = bridge
        self.gait = gait
        self.flight = flight
        self.sensors = sensors

        self.state = NavState.IDLE
        self.loco_mode = LocoMode.CRAWL

        self._prev_state = NavState.IDLE
        self._morph_target: Optional[LocoMode] = None
        self._morph_start: float = 0.0

        # Search pattern state
        self._search_heading: float = 0.0
        self._search_step: int = 0
        self._search_leg_len: float = SEARCH_GRID_STEP_MM

        # Avoid state
        self._avoid_start: float = 0.0
        self._avoid_dir: float = 0.0  # +1 or -1

        # Wall-follow state
        self._wall_follow_side: int = 0  # +1 = wall on left, -1 = wall on right

    # ── Main tick ───────────────────────────────────────────────────────
    def tick(self, dt: float) -> None:
        """Run one navigation cycle.  Call at ~20-50 Hz."""
        sensor_state = self.sensors.update()

        # Global emergency checks (override everything)
        if self._check_emergency(sensor_state):
            return

        handlers = {
            NavState.IDLE:        self._tick_idle,
            NavState.EXPLORING:   self._tick_exploring,
            NavState.AVOIDING:    self._tick_avoiding,
            NavState.MORPHING:    self._tick_morphing,
            NavState.SEARCHING:   self._tick_searching,
            NavState.APPROACHING: self._tick_approaching,
            NavState.HOVERING:    self._tick_hovering,
            NavState.LANDING:     self._tick_landing,
            NavState.EMERGENCY:   self._tick_emergency,
        }
        handler = handlers.get(self.state, self._tick_idle)
        cmd = handler(dt, sensor_state)

        if cmd:
            self._execute(dt, cmd)

    # ── State transitions ───────────────────────────────────────────────
    def _transition(self, new_state: NavState) -> None:
        if new_state != self.state:
            logger.info("NAV: %s → %s", self.state.value, new_state.value)
            self._prev_state = self.state
            self.state = new_state

    def start_exploring(self) -> None:
        self._transition(NavState.EXPLORING)

    def start_search(self) -> None:
        self._search_heading = 0.0
        self._search_step = 0
        self._transition(NavState.SEARCHING)

    def stop(self) -> None:
        self._transition(NavState.IDLE)

    # ── Emergency checks ────────────────────────────────────────────────
    def _check_emergency(self, s: SensorState) -> bool:
        # Critical battery
        if 0 < s.battery_mv < BATTERY_CRITICAL_MV:
            logger.critical("BATTERY CRITICAL %d mV — emergency landing", s.battery_mv)
            self._transition(NavState.EMERGENCY)
            self._emergency_action(s)
            return True
        # Severe gas
        if s.gas_hazard == GasHazard.HIGH:
            logger.critical("HIGH GAS HAZARD — retreat")
            self._transition(NavState.EMERGENCY)
            self._emergency_action(s)
            return True
        # Flight failsafe
        if (self.loco_mode == LocoMode.FLY
                and self.flight.state == FlightState.FAILSAFE):
            logger.critical("FC FAILSAFE — emergency")
            self._transition(NavState.EMERGENCY)
            return True
        return False

    def _emergency_action(self, s: SensorState) -> None:
        """React to emergency conditions."""
        if self.loco_mode == LocoMode.FLY:
            self.flight.auto_land()
        # Reverse away from gas source (assume front)
        self.bridge.send_estop()

    # ── Terrain → mode selection ────────────────────────────────────────
    def _select_mode(self, terrain: TerrainType) -> LocoMode:
        """Pick the optimal locomotion mode for the terrain."""
        if terrain == TerrainType.FLAT:
            return LocoMode.ROLL
        if terrain == TerrainType.ROUGH or terrain == TerrainType.STAIRS:
            return LocoMode.CRAWL
        if terrain == TerrainType.PIT:
            return LocoMode.FLY
        return self.loco_mode  # keep current

    def _request_morph(self, target: LocoMode) -> None:
        if target != self.loco_mode:
            self._morph_target = target
            self._morph_start = time.monotonic()
            self._prev_state = self.state
            self._transition(NavState.MORPHING)

    # ── State tick handlers ─────────────────────────────────────────────
    def _tick_idle(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        return None

    def _tick_exploring(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        # Check for mode change
        desired_mode = self._select_mode(s.terrain)
        if desired_mode != self.loco_mode:
            self._request_morph(desired_mode)
            return None

        # Check for obstacles
        if s.us_front > 0 and s.us_front < OBSTACLE_FRONT_CM:
            self._avoid_start = time.monotonic()
            self._avoid_dir = 1.0 if s.us_left > s.us_right else -1.0
            self._transition(NavState.AVOIDING)
            return None

        # Check for survivors
        if s.humans:
            self._transition(NavState.APPROACHING)
            return None

        # Low battery warning
        if 0 < s.battery_mv < BATTERY_LOW_MV:
            logger.warning("Battery low %d mV", s.battery_mv)

        # Drive forward
        return NavCommand(vx=120.0, vy=0.0, yaw_rate=0.0)

    def _tick_avoiding(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        elapsed = time.monotonic() - self._avoid_start

        # Phase 1: reverse briefly (0–0.5 s)
        if elapsed < 0.5:
            return NavCommand(vx=-80.0)

        # Phase 2: turn away (0.5–1.5 s)
        if elapsed < 1.5:
            return NavCommand(yaw_rate=self._avoid_dir * 60.0)

        # Phase 3: wall-follow if still blocked
        if s.us_front > 0 and s.us_front < OBSTACLE_FRONT_CM:
            self._avoid_start = time.monotonic()
            return NavCommand(yaw_rate=self._avoid_dir * 45.0)

        # Obstacle cleared
        self._transition(NavState.EXPLORING)
        return None

    def _tick_morphing(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        """Wait for mechanical reconfiguration."""
        elapsed = time.monotonic() - self._morph_start
        if elapsed < MORPH_SETTLE_S:
            return None  # wait

        if self._morph_target is not None:
            old = self.loco_mode
            self.loco_mode = self._morph_target
            mode_id = {LocoMode.CRAWL: MODE_CRAWL, LocoMode.ROLL: MODE_ROLL,
                       LocoMode.FLY: MODE_FLY}
            self.bridge.send_mode(mode_id[self.loco_mode])
            logger.info("Mode morphed: %s → %s", old.name, self.loco_mode.name)

            if self.loco_mode == LocoMode.CRAWL:
                self.bridge.send_home()
            elif self.loco_mode == LocoMode.FLY:
                self.flight.auto_takeoff()

            self._morph_target = None

        self._transition(self._prev_state)
        return None

    def _tick_searching(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        """Expanding square search pattern."""
        if s.humans:
            self._transition(NavState.APPROACHING)
            return None

        if s.us_front > 0 and s.us_front < OBSTACLE_FRONT_CM:
            self._avoid_start = time.monotonic()
            self._avoid_dir = 1.0
            self._transition(NavState.AVOIDING)
            return None

        # Spiral outward
        self._search_step += 1
        if self._search_step % 50 == 0:
            self._search_heading += 90.0
            self._search_leg_len += SEARCH_GRID_STEP_MM * 0.5

        heading_rad = math.radians(self._search_heading)
        return NavCommand(
            vx=100.0 * math.cos(heading_rad),
            vy=100.0 * math.sin(heading_rad),
        )

    def _tick_approaching(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        """Move toward detected survivor."""
        if not s.humans:
            # Lost contact — go back to searching
            self._transition(NavState.SEARCHING)
            return None

        human = s.humans[0]
        dist = human.x  # metres from sensor

        if dist < APPROACH_DIST_M:
            logger.info("Survivor reached at %.2f m — holding position", dist)
            if self.loco_mode == LocoMode.FLY:
                self._transition(NavState.HOVERING)
            else:
                self._transition(NavState.IDLE)
            return None

        # Proportional approach speed
        speed = min(150.0, dist * 100.0)
        return NavCommand(vx=speed)

    def _tick_hovering(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        """Aerial station-keeping."""
        self.flight.altitude_hold(target_cm=200)
        # Check if we should land
        if 0 < s.battery_mv < BATTERY_LOW_MV:
            self._transition(NavState.LANDING)
        return None

    def _tick_landing(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        self.flight.auto_land()
        self._request_morph(LocoMode.CRAWL)
        return None

    def _tick_emergency(self, dt: float, s: SensorState) -> Optional[NavCommand]:
        """In emergency state — stop and wait for operator."""
        if self.loco_mode == LocoMode.FLY and self.flight.state != FlightState.DISARMED:
            self.flight.auto_land()
        self.bridge.send_estop()
        return None

    # ── Command execution ───────────────────────────────────────────────
    def _execute(self, dt: float, cmd: NavCommand) -> None:
        """Translate NavCommand into hardware commands."""
        if self.loco_mode == LocoMode.CRAWL:
            angles = self.gait.update(dt, cmd.vx, cmd.vy, cmd.yaw_rate)
            tuples = angles_to_tuple_list(angles)
            self.bridge.send_all_legs(tuples)

        elif self.loco_mode == LocoMode.ROLL:
            if cmd.wheel_speeds:
                self.bridge.send_wheel_speeds(cmd.wheel_speeds)
            else:
                # Differential drive from vx/vy/yaw
                # Mecanum-style mixing for 6 omni-wheels
                speeds = self._omni_mix(cmd.vx, cmd.vy, cmd.yaw_rate)
                self.bridge.send_wheel_speeds(speeds)

        elif self.loco_mode == LocoMode.FLY:
            # Map velocity commands to flight attitude
            max_v = 500.0  # mm/s full scale
            self.flight.set_attitude(
                roll=cmd.vy / max_v,
                pitch=cmd.vx / max_v,
                yaw=cmd.yaw_rate / 180.0,
                throttle=0.5,
            )

    @staticmethod
    def _omni_mix(vx: float, vy: float, yaw: float) -> list[float]:
        """Mix velocity commands into 6 omni-wheel speeds (-100…+100 %).

        Wheel layout (looking down, front = +X):
            FR(0)=30°  MR(1)=90°  RR(2)=150°
            FL(5)=330° ML(4)=270° RL(3)=210°

        Each wheel's axis is tangent to its mount circle.  Speed is the
        dot product of the velocity vector with the wheel's drive direction
        plus a yaw term.
        """
        mount_angles = [30, 90, 150, 210, 270, 330]  # FR MR RR RL ML FL
        # Reorder to protocol order: FR MR RR FL ML RL
        order = [0, 1, 2, 5, 4, 3]
        speeds: list[float] = []
        max_speed = max(abs(vx) + abs(vy) + abs(yaw) * 2.0, 1e-6)
        for idx in order:
            angle_rad = math.radians(mount_angles[idx])
            # Drive direction is tangent: perpendicular to mount angle
            drive_x = -math.sin(angle_rad)
            drive_y = math.cos(angle_rad)
            speed = (vx * drive_x + vy * drive_y) / max_speed * 100.0
            speed += yaw / 180.0 * 50.0  # yaw contribution
            speeds.append(max(-100.0, min(100.0, speed)))
        return speeds
