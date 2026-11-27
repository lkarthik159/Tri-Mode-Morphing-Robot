#!/usr/bin/env python3
"""
Astra Quad — Main entry point for the Raspberry Pi 5 control stack.

Initialises all subsystems and runs a 50 Hz control loop that dispatches
to the active locomotion mode:
  CRAWL  → gait controller → IK → ESP32 servos
  ROLL   → omni-wheel mixer → ESP32 ESCs
  FLY    → FlightManager → STM32 F405

Usage:
    python robot_main.py                      # normal operation
    python robot_main.py --simulate           # no real hardware
    python robot_main.py --mode roll          # start in ROLL mode
    python robot_main.py --esp32 /dev/ttyUSB0 # explicit ESP32 port
"""
from __future__ import annotations

import argparse
import logging
import signal
import sys
import time
from typing import Optional

from esp32_bridge import ESP32SerialBridge, MODE_CRAWL, MODE_ROLL, MODE_FLY
from flight_manager import FlightManager
from gait_controller import GaitController, GaitType, GaitParams, angles_to_tuple_list
from inverse_kinematics import LegIK, default_foot_positions, compute_body_ik
from sensor_fusion import SensorFusion, SensorState, TerrainType, GasHazard
from autonomous_navigator import AutonomousNavigator, NavState, LocoMode

logger = logging.getLogger("astra_quad")

# ── Constants ───────────────────────────────────────────────────────────────
CONTROL_HZ       = 50
CONTROL_DT       = 1.0 / CONTROL_HZ
SENSOR_LOG_HZ    = 2       # log sensor state every N seconds
STATUS_PRINT_HZ  = 1


class AstraQuadRobot:
    """Top-level orchestrator for the Astra Quad tri-mode robot.

    Parameters
    ----------
    esp32_port : str
        USB serial port to the ESP32.
    fc_port : str
        UART port to the STM32 F405 flight controller.
    lidar_port : str
        USB serial port for the RPLidar A1M8.
    mmwave_port : str
        USB/UART port for the TI IWR1443.
    simulate : bool
        If True, skip hardware initialisation (dry-run / desk testing).
    initial_mode : str
        Starting locomotion mode: ``crawl``, ``roll``, or ``fly``.
    """

    def __init__(
        self,
        esp32_port: str = "/dev/ttyUSB0",
        fc_port: str = "/dev/ttyAMA0",
        lidar_port: str = "/dev/ttyUSB1",
        mmwave_port: str = "/dev/ttyUSB2",
        simulate: bool = False,
        initial_mode: str = "crawl",
    ) -> None:
        self._simulate = simulate
        self._running = False
        self._start_time: float = 0.0

        # ── Subsystem instantiation ─────────────────────────────────────
        self.bridge = ESP32SerialBridge(port=esp32_port)
        self.flight = FlightManager(port=fc_port)
        self.gait = GaitController(
            gait_type=GaitType.TRIPOD,
            params=GaitParams(
                stride_length=80.0,
                step_height=45.0,
                body_height=-120.0,
                cycle_time=0.6,
            ),
        )
        self.sensors = SensorFusion(
            esp32_bridge=self.bridge,
            lidar_port=lidar_port,
            mmwave_port=mmwave_port,
        )
        self.navigator = AutonomousNavigator(
            bridge=self.bridge,
            gait=self.gait,
            flight=self.flight,
            sensors=self.sensors,
        )

        # Initial mode
        mode_map = {"crawl": LocoMode.CRAWL, "roll": LocoMode.ROLL, "fly": LocoMode.FLY}
        self.navigator.loco_mode = mode_map.get(initial_mode.lower(), LocoMode.CRAWL)

        # Leg solvers (kept for direct IK use outside gait)
        self._leg_solvers = {i: LegIK(i) for i in range(6)}

    # ── Lifecycle ───────────────────────────────────────────────────────
    def start(self) -> None:
        """Open all hardware links and begin the control loop."""
        logger.info("═══════════════════════════════════════════════════")
        logger.info("  ASTRA QUAD — Tri-Mode Morphing Robot  v1.0")
        logger.info("  Mode: %s  |  Simulate: %s", self.navigator.loco_mode.name, self._simulate)
        logger.info("═══════════════════════════════════════════════════")

        if not self._simulate:
            try:
                self.bridge.open()
                logger.info("ESP32 bridge: ONLINE")
            except Exception as exc:
                logger.error("ESP32 bridge failed: %s", exc)
                if not self._simulate:
                    raise

            try:
                self.flight.open()
                logger.info("Flight controller: ONLINE")
            except Exception as exc:
                logger.warning("Flight controller unavailable: %s (non-fatal)", exc)

            self.sensors.start()
            logger.info("Sensor fusion: ONLINE")

            # Set initial mode on ESP32
            mode_id = {LocoMode.CRAWL: MODE_CRAWL, LocoMode.ROLL: MODE_ROLL,
                       LocoMode.FLY: MODE_FLY}
            self.bridge.send_mode(mode_id[self.navigator.loco_mode])

            # Home position
            self.bridge.send_home()
            time.sleep(0.5)

        self._running = True
        self._start_time = time.monotonic()
        logger.info("Control loop starting at %d Hz", CONTROL_HZ)

        self._run_loop()

    def stop(self) -> None:
        """Gracefully shut down all subsystems."""
        logger.info("Shutdown initiated…")
        self._running = False

        if not self._simulate:
            # Safe stop sequence
            self.bridge.send_estop()
            self.bridge.send_home()
            time.sleep(0.3)

            self.sensors.stop()
            self.flight.close()
            self.bridge.close()

        logger.info("Astra Quad stopped.  Uptime: %.1fs",
                     time.monotonic() - self._start_time)

    # ── Main control loop ───────────────────────────────────────────────
    def _run_loop(self) -> None:
        """50 Hz control loop — runs until ``self._running`` is False."""
        last_status = time.monotonic()
        loop_count = 0

        while self._running:
            t0 = time.monotonic()

            try:
                self._control_tick(CONTROL_DT)
            except Exception as exc:
                logger.error("Control tick error: %s", exc, exc_info=True)

            # Periodic status print
            loop_count += 1
            now = time.monotonic()
            if now - last_status >= (1.0 / STATUS_PRINT_HZ):
                self._log_status(loop_count, now)
                last_status = now
                loop_count = 0

            # Maintain fixed rate
            elapsed = time.monotonic() - t0
            sleep_time = CONTROL_DT - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
            elif elapsed > CONTROL_DT * 2:
                logger.warning("Control loop overrun: %.1f ms (target %.1f ms)",
                               elapsed * 1000, CONTROL_DT * 1000)

    def _control_tick(self, dt: float) -> None:
        """Single iteration of the control loop."""
        if self._simulate:
            # Simulate: just run navigator logic without hardware
            self.navigator.tick(dt)
            return

        # Let the autonomous navigator handle everything
        self.navigator.tick(dt)

    def _log_status(self, loops: int, now: float) -> None:
        """Print a compact status line."""
        s = self.sensors.update() if not self._simulate else SensorState()
        uptime = now - self._start_time
        logger.info(
            "[%6.1fs] nav=%-11s mode=%-5s  "
            "US F/R/L/R=%3d/%3d/%3d/%3d  batt=%5dmV  "
            "gas CH4=%4d CO=%4d  loops/s=%d",
            uptime,
            self.navigator.state.value,
            self.navigator.loco_mode.name,
            s.us_front, s.us_rear, s.us_left, s.us_right,
            s.battery_mv,
            s.gas_ch4, s.gas_co,
            loops,
        )

    # ── Direct control helpers (for manual / teleop use) ────────────────
    def set_mode(self, mode: str) -> None:
        """Switch locomotion mode by name."""
        m = {"crawl": LocoMode.CRAWL, "roll": LocoMode.ROLL, "fly": LocoMode.FLY}
        if mode.lower() in m:
            self.navigator._request_morph(m[mode.lower()])

    def manual_walk(self, vx: float, vy: float, yaw_rate: float) -> None:
        """Direct gait command (bypasses navigator)."""
        angles = self.gait.update(CONTROL_DT, vx, vy, yaw_rate)
        tuples = angles_to_tuple_list(angles)
        if not self._simulate:
            self.bridge.send_all_legs(tuples)

    def manual_wheels(self, speeds: list[float]) -> None:
        """Direct wheel speed command."""
        if not self._simulate:
            self.bridge.send_wheel_speeds(speeds)

    def home(self) -> None:
        """Move all servos to home."""
        if not self._simulate:
            self.bridge.send_home()

    def estop(self) -> None:
        """Emergency stop."""
        logger.critical("E-STOP activated!")
        if not self._simulate:
            self.bridge.send_estop()
            if self.flight.state not in (FlightState.DISARMED,):
                self.flight.disarm()
        self.navigator._transition(NavState.EMERGENCY)


# ── Signal handlers ─────────────────────────────────────────────────────────

_robot_instance: Optional[AstraQuadRobot] = None


def _signal_handler(signum: int, frame: object) -> None:
    """Graceful shutdown on SIGINT / SIGTERM."""
    sig_name = signal.Signals(signum).name
    logger.info("Received %s — shutting down", sig_name)
    if _robot_instance:
        _robot_instance.stop()
    sys.exit(0)


# ── CLI entry point ─────────────────────────────────────────────────────────

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Astra Quad — Tri-Mode Morphing Robot Controller",
    )
    parser.add_argument(
        "--simulate", action="store_true",
        help="Run without real hardware (dry-run mode).",
    )
    parser.add_argument(
        "--mode", choices=["crawl", "roll", "fly"], default="crawl",
        help="Initial locomotion mode (default: crawl).",
    )
    parser.add_argument(
        "--esp32", default="/dev/ttyUSB0",
        help="ESP32 serial port (default: /dev/ttyUSB0).",
    )
    parser.add_argument(
        "--fc", default="/dev/ttyAMA0",
        help="Flight controller UART port (default: /dev/ttyAMA0).",
    )
    parser.add_argument(
        "--lidar", default="/dev/ttyUSB1",
        help="RPLidar serial port (default: /dev/ttyUSB1).",
    )
    parser.add_argument(
        "--mmwave", default="/dev/ttyUSB2",
        help="mmWave radar serial port (default: /dev/ttyUSB2).",
    )
    parser.add_argument(
        "--gait", choices=["tripod", "ripple", "wave"], default="tripod",
        help="Initial gait type (default: tripod).",
    )
    parser.add_argument(
        "--log-level", default="INFO",
        choices=["DEBUG", "INFO", "WARNING", "ERROR"],
        help="Logging verbosity (default: INFO).",
    )
    parser.add_argument(
        "--autonomous", action="store_true",
        help="Start in autonomous exploration mode.",
    )
    return parser.parse_args()


def main() -> None:
    global _robot_instance

    args = parse_args()

    # Logging setup
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s [%(levelname)-7s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    # Register signal handlers
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    # Build robot
    robot = AstraQuadRobot(
        esp32_port=args.esp32,
        fc_port=args.fc,
        lidar_port=args.lidar,
        mmwave_port=args.mmwave,
        simulate=args.simulate,
        initial_mode=args.mode,
    )
    _robot_instance = robot

    # Set gait
    gait_map = {"tripod": GaitType.TRIPOD, "ripple": GaitType.RIPPLE, "wave": GaitType.WAVE}
    robot.gait.set_gait(gait_map.get(args.gait, GaitType.TRIPOD))

    # Start autonomous if requested
    if args.autonomous:
        robot.navigator.start_exploring()

    try:
        robot.start()
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()


if __name__ == "__main__":
    main()
