"""
Gait Controller — Generates foot trajectories for hexapod locomotion.

Supports three gait patterns:
  Tripod  — 2 groups, fastest, 50 % duty factor.
  Ripple  — 3 groups, smooth, 67 % duty factor.
  Wave    — 6 groups, most stable, 83 % duty factor.

Each gait cycles through swing (foot in air) and stance (foot on ground)
phases.  Swing trajectories use cubic Bézier curves for smooth lift-off
and touch-down.  The controller outputs foot targets in body frame which
are fed through :func:`inverse_kinematics.compute_body_ik` to produce
servo angles.
"""
from __future__ import annotations

import enum
import logging
import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from inverse_kinematics import (
    JointAngles,
    LegIK,
    LEG_MOUNT_ANGLES,
    MOUNT_RADIUS,
    COXA_LENGTH,
    FEMUR_LENGTH,
    compute_body_ik,
    default_foot_positions,
)

logger = logging.getLogger(__name__)


# ── Gait types ──────────────────────────────────────────────────────────────

class GaitType(enum.Enum):
    TRIPOD = "tripod"
    RIPPLE = "ripple"
    WAVE   = "wave"


# Phase groups: each sub-list contains the leg IDs that swing together.
GAIT_GROUPS: dict[GaitType, list[list[int]]] = {
    # Tripod: FR(0), ML(4), RR(2) vs MR(1), FL(5), RL(3)
    GaitType.TRIPOD: [[0, 4, 2], [1, 5, 3]],
    # Ripple: 3 groups of 2
    GaitType.RIPPLE: [[0, 3], [1, 4], [2, 5]],
    # Wave: each leg is its own group
    GaitType.WAVE: [[0], [1], [2], [3], [4], [5]],
}


@dataclass
class GaitParams:
    """Tunable gait parameters."""
    stride_length: float = 80.0    # mm per step (full stride)
    step_height: float = 45.0      # mm lift during swing
    body_height: float = -120.0    # mm (negative = below body plane)
    cycle_time: float = 0.6        # seconds for one full gait cycle
    body_sway: float = 0.0         # mm lateral body sway amplitude
    body_pitch_comp: float = 0.0   # degrees forward-tilt compensation


# ── Bézier helpers ──────────────────────────────────────────────────────────

def _cubic_bezier(t: float, p0: np.ndarray, p1: np.ndarray,
                  p2: np.ndarray, p3: np.ndarray) -> np.ndarray:
    """Evaluate cubic Bézier at parameter *t* ∈ [0, 1].

    B(t) = (1-t)³P₀ + 3(1-t)²tP₁ + 3(1-t)t²P₂ + t³P₃
    """
    u = 1.0 - t
    return u**3 * p0 + 3 * u**2 * t * p1 + 3 * u * t**2 * p2 + t**3 * p3


def _swing_trajectory(
    start: np.ndarray,
    end: np.ndarray,
    height: float,
    t: float,
) -> np.ndarray:
    """Compute a smooth swing foot position using a cubic Bézier curve.

    Control points:
      P0 = start
      P1 = start + (1/3)(end-start) + [0, 0, height]
      P2 = start + (2/3)(end-start) + [0, 0, height]
      P3 = end
    """
    p0 = start.copy()
    p3 = end.copy()
    lift = np.array([0.0, 0.0, height])
    p1 = p0 + (p3 - p0) / 3.0 + lift
    p2 = p0 + 2.0 * (p3 - p0) / 3.0 + lift
    return _cubic_bezier(t, p0, p1, p2, p3)


# ── Gait Controller ────────────────────────────────────────────────────────

class GaitController:
    """Generates time-stepped foot targets and servo angles for hexapod gaits.

    Parameters
    ----------
    gait_type : GaitType
        Initial gait pattern.
    params : GaitParams | None
        Tunable parameters (defaults used if None).
    """

    def __init__(
        self,
        gait_type: GaitType = GaitType.TRIPOD,
        params: Optional[GaitParams] = None,
    ) -> None:
        self.gait_type = gait_type
        self.params = params or GaitParams()
        self._phase: float = 0.0  # 0.0 … 1.0, advances each update
        self._leg_solvers: dict[int, LegIK] = {i: LegIK(i) for i in range(6)}

        # Neutral (standing) foot positions — computed once
        self._neutral = default_foot_positions(self.params.body_height)
        self._neutral_arr: dict[int, np.ndarray] = {
            k: np.array(v, dtype=np.float64) for k, v in self._neutral.items()
        }

    # ── Configuration ───────────────────────────────────────────────────
    def set_gait(self, gait_type: GaitType) -> None:
        self.gait_type = gait_type
        self._phase = 0.0
        logger.info("Gait set to %s", gait_type.value)

    def set_params(self, **kwargs: float) -> None:
        for k, v in kwargs.items():
            if hasattr(self.params, k):
                setattr(self.params, k, v)
        # Recompute neutral positions if body height changed
        self._neutral = default_foot_positions(self.params.body_height)
        self._neutral_arr = {
            k: np.array(v, dtype=np.float64) for k, v in self._neutral.items()
        }

    # ── Main update ─────────────────────────────────────────────────────
    def update(
        self,
        dt: float,
        vx: float = 0.0,
        vy: float = 0.0,
        yaw_rate: float = 0.0,
    ) -> dict[int, JointAngles]:
        """Advance the gait by *dt* seconds and return servo angles.

        Parameters
        ----------
        dt : float
            Time step in seconds.
        vx : float
            Forward velocity command (mm/s).
        vy : float
            Lateral velocity command (mm/s, positive = left).
        yaw_rate : float
            Rotational velocity command (deg/s, positive = CCW).

        Returns
        -------
        dict[int, JointAngles]
            Joint angles for each leg (0-5), ready to send to ESP32.
        """
        groups = GAIT_GROUPS[self.gait_type]
        n_groups = len(groups)
        duty = 1.0 - 1.0 / n_groups  # stance fraction

        # Advance phase
        if self.params.cycle_time > 0:
            self._phase += dt / self.params.cycle_time
            self._phase %= 1.0

        # Speed factor: scale stride by velocity magnitude
        speed = math.sqrt(vx * vx + vy * vy + (yaw_rate * 2.0) ** 2)
        if speed < 1e-3:
            # Standing still — return neutral pose
            return compute_body_ik(self._neutral, leg_solvers=self._leg_solvers)

        # Normalize direction
        inv_speed = 1.0 / max(speed, 1e-6)
        dir_x = vx * inv_speed
        dir_y = vy * inv_speed

        # Scale stride length by speed, capped at max stride
        stride = min(self.params.stride_length, speed * self.params.cycle_time)

        foot_targets: dict[int, tuple[float, float, float]] = {}

        for group_idx, leg_ids in enumerate(groups):
            # Each group has an offset phase
            group_phase = (self._phase - group_idx / n_groups) % 1.0

            for leg_id in leg_ids:
                neutral = self._neutral_arr[leg_id]
                mount_angle = math.radians(LEG_MOUNT_ANGLES[leg_id])

                # Stride direction in body frame
                # Linear component
                step_dx = dir_x * stride * 0.5
                step_dy = dir_y * stride * 0.5

                # Rotational component (arc around body centre)
                yaw_rad = math.radians(yaw_rate) * self.params.cycle_time * 0.5
                foot_radius = math.sqrt(neutral[0] ** 2 + neutral[1] ** 2)
                arc = foot_radius * yaw_rad
                # Tangential direction at this leg's position
                tang_x = -math.sin(mount_angle) * arc * 0.5
                tang_y = math.cos(mount_angle) * arc * 0.5

                total_dx = step_dx + tang_x
                total_dy = step_dy + tang_y

                # Start/end of stride relative to neutral
                stride_start = neutral + np.array([-total_dx, -total_dy, 0.0])
                stride_end = neutral + np.array([total_dx, total_dy, 0.0])

                if group_phase < (1.0 - duty):
                    # ── Swing phase ─────────────────────────────────────
                    swing_t = group_phase / (1.0 - duty)
                    pos = _swing_trajectory(
                        stride_start, stride_end,
                        self.params.step_height, swing_t,
                    )
                else:
                    # ── Stance phase ────────────────────────────────────
                    # Linear interpolation from end → start (pushing ground backward)
                    stance_t = (group_phase - (1.0 - duty)) / duty
                    pos = stride_end + stance_t * (stride_start - stride_end)

                foot_targets[leg_id] = (float(pos[0]), float(pos[1]), float(pos[2]))

        # Body attitude compensation (optional pitch comp & sway)
        body_roll = self.params.body_sway * math.sin(2.0 * math.pi * self._phase)
        body_pitch = self.params.body_pitch_comp

        return compute_body_ik(
            foot_targets,
            body_attitude=(body_roll, body_pitch, 0.0),
            leg_solvers=self._leg_solvers,
        )

    # ── Convenience ─────────────────────────────────────────────────────
    def stand(self) -> dict[int, JointAngles]:
        """Return angles for a neutral standing pose."""
        return compute_body_ik(self._neutral, leg_solvers=self._leg_solvers)

    def sit(self) -> dict[int, JointAngles]:
        """Return angles for a compact sitting pose (legs folded in)."""
        sit_positions = default_foot_positions(body_height=-60.0)
        return compute_body_ik(sit_positions, leg_solvers=self._leg_solvers)


def angles_to_tuple_list(
    angles: dict[int, JointAngles],
) -> list[tuple[float, float, float]]:
    """Convert angle dict to ordered list for :meth:`ESP32SerialBridge.send_all_legs`.

    Returns list of 6 (coxa, femur, tibia) tuples in order:
    FR(0), MR(1), RR(2), FL(5), ML(4), RL(3).

    Note: ESP32 mapping  — Board 0 channels: FR, MR, RR;
                            Board 1 channels: FL, ML, RL.
    The send order expected by the protocol is:
        FR(0), MR(1), RR(2), FL(5), ML(4), RL(3)
    """
    # Protocol order mapping
    order = [0, 1, 2, 5, 4, 3]
    result: list[tuple[float, float, float]] = []
    for leg_id in order:
        a = angles.get(leg_id, JointAngles(0, 0, 0))
        result.append((a.coxa, a.femur, a.tibia))
    return result
