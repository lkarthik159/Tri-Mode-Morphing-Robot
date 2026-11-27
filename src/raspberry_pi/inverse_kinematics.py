"""
Inverse Kinematics — Analytical 3-DOF IK for a hexapod leg.

Each leg has three revolute joints:
  Coxa  – rotates the leg in the horizontal (body XY) plane.
  Femur – lifts/lowers the upper leg segment in the vertical plane.
  Tibia – extends/retracts the lower leg segment in the vertical plane.

Coordinate frame (body-centered, Z-up):
  +X = forward (front of robot)
  +Y = left
  +Z = up

All angles are in **degrees**.  Positive femur lifts the leg up;
positive tibia extends the foot downward/outward.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)

# ── Geometry constants (millimetres) ────────────────────────────────────────
COXA_LENGTH: float = 52.0
FEMUR_LENGTH: float = 115.0
TIBIA_LENGTH: float = 148.0
MOUNT_RADIUS: float = 92.0  # distance from body centre to coxa pivot

# Leg mount angles (degrees, CCW from +X / front)
LEG_MOUNT_ANGLES: dict[int, float] = {
    0: 30.0,    # FR  — Front Right
    1: 90.0,    # MR  — Mid Right
    2: 150.0,   # RR  — Rear Right
    3: 210.0,   # RL  — Rear Left
    4: 270.0,   # ML  — Mid Left
    5: 330.0,   # FL  — Front Left
}

LEG_NAMES: dict[int, str] = {
    0: "FR", 1: "MR", 2: "RR",
    3: "RL", 4: "ML", 5: "FL",
}

# Servo physical limits (degrees)
COXA_MIN, COXA_MAX = -60.0, 60.0
FEMUR_MIN, FEMUR_MAX = -90.0, 90.0
TIBIA_MIN, TIBIA_MAX = -135.0, 45.0


@dataclass(frozen=True)
class JointAngles:
    """Joint angles in degrees for a single leg."""
    coxa: float
    femur: float
    tibia: float


@dataclass(frozen=True)
class FootPosition:
    """3-D foot position (mm) in body frame."""
    x: float
    y: float
    z: float


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _safe_acos(v: float) -> float:
    """Clamped acos to avoid domain errors from floating-point noise."""
    return math.acos(_clamp(v, -1.0, 1.0))


class LegIK:
    """Analytical 3-DOF inverse/forward kinematics for one hexapod leg.

    Parameters
    ----------
    leg_id : int
        Leg index 0-5 (FR, MR, RR, RL, ML, FL).
    coxa_len, femur_len, tibia_len : float
        Link lengths in mm (default: Astra Quad geometry).
    mount_angle : float | None
        Override for the leg's mount angle (degrees).
    """

    def __init__(
        self,
        leg_id: int,
        coxa_len: float = COXA_LENGTH,
        femur_len: float = FEMUR_LENGTH,
        tibia_len: float = TIBIA_LENGTH,
        mount_angle: Optional[float] = None,
    ) -> None:
        self.leg_id = leg_id
        self.L1 = coxa_len
        self.L2 = femur_len
        self.L3 = tibia_len
        self.mount_angle_deg = mount_angle if mount_angle is not None else LEG_MOUNT_ANGLES[leg_id]
        self.mount_angle_rad = math.radians(self.mount_angle_deg)

        # Coxa pivot in body frame
        self.mount_x = MOUNT_RADIUS * math.cos(self.mount_angle_rad)
        self.mount_y = MOUNT_RADIUS * math.sin(self.mount_angle_rad)

    # ── Inverse Kinematics ──────────────────────────────────────────────
    def solve(self, x: float, y: float, z: float) -> JointAngles:
        """Compute joint angles for a desired foot position in body frame.

        Parameters
        ----------
        x, y, z : float
            Target foot position in body-centred frame (mm).

        Returns
        -------
        JointAngles
            Coxa, femur, tibia angles in degrees.

        Raises
        ------
        ValueError
            If the target is outside the reachable workspace.

        Math
        ----
        1. Translate target into the leg's local frame relative to the
           coxa pivot.
        2. Coxa angle = atan2(local_y, local_x).
        3. Project onto the vertical plane defined by the coxa angle.
           Let r = horizontal distance from coxa to foot minus coxa length,
               d = vertical distance (z).
        4. Use the law of cosines on the femur–tibia triangle to find
           tibia angle, then femur angle.
        """
        # Step 1: translate to coxa-pivot-relative coords
        dx = x - self.mount_x
        dy = y - self.mount_y

        # Step 2: coxa angle — rotation in the horizontal plane
        #   Measured from the leg's mounting direction.
        coxa_rad = math.atan2(dy, dx) - self.mount_angle_rad
        coxa_deg = math.degrees(coxa_rad)
        coxa_deg = _clamp(coxa_deg, COXA_MIN, COXA_MAX)

        # Step 3: project onto the leg's vertical plane
        #   Horizontal reach from coxa pivot along the leg direction
        horiz_dist = math.sqrt(dx * dx + dy * dy)
        # Distance from femur pivot to foot in the vertical plane
        r = horiz_dist - self.L1   # subtract coxa link
        d = z                       # vertical (z-up)
        reach_sq = r * r + d * d
        reach = math.sqrt(reach_sq)

        # Reachability check
        max_reach = self.L2 + self.L3
        min_reach = abs(self.L2 - self.L3)
        if reach > max_reach or reach < min_reach:
            raise ValueError(
                f"Leg {LEG_NAMES[self.leg_id]}: target ({x:.1f},{y:.1f},{z:.1f}) "
                f"reach={reach:.1f} outside [{min_reach:.1f}, {max_reach:.1f}]"
            )

        # Step 4: law of cosines
        #   cos(tibia_interior) = (L2² + L3² - reach²) / (2·L2·L3)
        cos_tibia = (self.L2**2 + self.L3**2 - reach_sq) / (2.0 * self.L2 * self.L3)
        tibia_interior = _safe_acos(cos_tibia)
        # Tibia servo angle: 0° when fully extended (π interior)
        tibia_deg = math.degrees(tibia_interior) - 180.0

        #   cos(alpha) = (L2² + reach² - L3²) / (2·L2·reach)
        cos_alpha = (self.L2**2 + reach_sq - self.L3**2) / (2.0 * self.L2 * reach)
        alpha = _safe_acos(cos_alpha)

        # Angle of the reach vector from horizontal
        gamma = math.atan2(d, r)

        # Femur servo angle: measured from horizontal
        femur_deg = math.degrees(gamma + alpha)

        # Clamp to servo limits
        femur_deg = _clamp(femur_deg, FEMUR_MIN, FEMUR_MAX)
        tibia_deg = _clamp(tibia_deg, TIBIA_MIN, TIBIA_MAX)

        return JointAngles(coxa=coxa_deg, femur=femur_deg, tibia=tibia_deg)

    # ── Forward Kinematics ──────────────────────────────────────────────
    def forward_kinematics(self, angles: JointAngles) -> FootPosition:
        """Compute foot position in body frame from joint angles.

        Parameters
        ----------
        angles : JointAngles
            Joint angles in degrees.

        Returns
        -------
        FootPosition
            (x, y, z) in body frame (mm).
        """
        coxa_rad = math.radians(angles.coxa) + self.mount_angle_rad
        femur_rad = math.radians(angles.femur)
        tibia_rad = math.radians(angles.tibia + 180.0)  # interior angle

        # Vertical plane
        r2 = self.L2 * math.cos(femur_rad)
        z2 = self.L2 * math.sin(femur_rad)

        # Tibia extends from femur endpoint
        femur_plus_tibia_angle = femur_rad - (math.pi - tibia_rad)
        r3 = self.L3 * math.cos(femur_plus_tibia_angle)
        z3 = self.L3 * math.sin(femur_plus_tibia_angle)

        # Total horizontal reach from coxa pivot
        r_total = self.L1 + r2 + r3

        # Map back to body frame
        fx = self.mount_x + r_total * math.cos(coxa_rad)
        fy = self.mount_y + r_total * math.sin(coxa_rad)
        fz = z2 + z3

        return FootPosition(x=fx, y=fy, z=fz)

    # ── Workspace check ─────────────────────────────────────────────────
    def in_workspace(self, x: float, y: float, z: float) -> bool:
        """Return True if the foot position is reachable."""
        try:
            self.solve(x, y, z)
            return True
        except ValueError:
            return False


# ── Body attitude compensation ──────────────────────────────────────────────

def _rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Build a 3×3 rotation matrix from Euler angles (degrees, ZYX order).

    Convention: Rz(yaw) · Ry(pitch) · Rx(roll).
    """
    cr, sr = math.cos(math.radians(roll)),  math.sin(math.radians(roll))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cy, sy = math.cos(math.radians(yaw)),   math.sin(math.radians(yaw))

    return np.array([
        [cy * cp,  cy * sp * sr - sy * cr,  cy * sp * cr + sy * sr],
        [sy * cp,  sy * sp * sr + cy * cr,  sy * sp * cr - cy * sr],
        [-sp,      cp * sr,                  cp * cr               ],
    ], dtype=np.float64)


def compute_body_ik(
    foot_targets: dict[int, tuple[float, float, float]],
    body_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    body_attitude: tuple[float, float, float] = (0.0, 0.0, 0.0),
    leg_solvers: Optional[dict[int, LegIK]] = None,
) -> dict[int, JointAngles]:
    """Compute servo angles for all legs with body pose compensation.

    Parameters
    ----------
    foot_targets : dict[int, (x, y, z)]
        Desired foot positions in body frame for each leg_id.
    body_offset : (dx, dy, dz)
        Translational shift of the body centre (mm).
    body_attitude : (roll, pitch, yaw)
        Body Euler angles in degrees.
    leg_solvers : dict[int, LegIK] | None
        Pre-built solvers; created on the fly if None.

    Returns
    -------
    dict[int, JointAngles]
        Joint angles per leg.

    Notes
    -----
    The body pose is *subtracted* from the foot targets so that the feet
    stay in place while the body moves/tilts.  The inverse rotation and
    translation transform each target from the world frame into the
    body-relative frame expected by :meth:`LegIK.solve`.
    """
    if leg_solvers is None:
        leg_solvers = {i: LegIK(i) for i in range(6)}

    dx, dy, dz = body_offset
    rot = _rotation_matrix(*body_attitude)
    rot_inv = rot.T  # orthogonal → inverse == transpose

    result: dict[int, JointAngles] = {}
    for leg_id, (fx, fy, fz) in foot_targets.items():
        # Foot in world frame → body-relative frame
        world = np.array([fx - dx, fy - dy, fz - dz], dtype=np.float64)
        local = rot_inv @ world
        result[leg_id] = leg_solvers[leg_id].solve(float(local[0]), float(local[1]), float(local[2]))

    return result


# ── Default foot positions (standing neutral) ──────────────────────────────

def default_foot_positions(body_height: float = -120.0) -> dict[int, tuple[float, float, float]]:
    """Return neutral standing foot positions for all 6 legs.

    Each foot is placed directly outward from its coxa pivot at a
    comfortable horizontal reach, with z = body_height (negative = below
    body).
    """
    reach = COXA_LENGTH + FEMUR_LENGTH * 0.7  # comfortable reach ≈ 132 mm
    positions: dict[int, tuple[float, float, float]] = {}
    for leg_id, angle_deg in LEG_MOUNT_ANGLES.items():
        angle_rad = math.radians(angle_deg)
        cx = MOUNT_RADIUS * math.cos(angle_rad)
        cy = MOUNT_RADIUS * math.sin(angle_rad)
        fx = cx + reach * math.cos(angle_rad)
        fy = cy + reach * math.sin(angle_rad)
        positions[leg_id] = (fx, fy, body_height)
    return positions
