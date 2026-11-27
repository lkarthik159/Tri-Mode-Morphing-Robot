"""Autonomous navigation, mode selection, SLAM integration, and rescue search planning."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple


class LocomotionMode(str, Enum):
    """Astra Quad tri-mode locomotion states."""

    CRAWL = "crawl"
    LOCK_AND_ROLL = "lock_and_roll"
    TRANSFORM_AND_FLY = "transform_and_fly"


@dataclass
class SensorFusionState:
    """Fused environmental telemetry consumed by the Navigator."""

    position: Tuple[float, float] = (0.0, 0.0)
    heading_rad: float = 0.0
    lidar_min_dist_m: float = 5.0
    depth_drop_m: float = 0.0
    terrain_roughness: float = 0.1
    water_detected: bool = False
    gas_hazard_level: float = 0.0
    survivor_locked: bool = False


@dataclass
class Waypoint:
    """Target 3D rescue waypoint with optional altitude for flight traversal."""

    x: float
    y: float
    z: float = 0.0


@dataclass
class SlamOccupancyGrid:
    """Lightweight 2D SLAM occupancy grid updated from LiDAR/depth scans."""

    resolution_m: float = 0.5
    occupied: set[Tuple[int, int]] = field(default_factory=set)

    def to_cell(self, x: float, y: float) -> Tuple[int, int]:
        """Convert world coordinates (m) to integer grid indices."""
        return (int(round(x / self.resolution_m)), int(round(y / self.resolution_m)))

    def to_world(self, cell: Tuple[int, int]) -> Tuple[float, float]:
        """Convert integer grid indices back to world coordinates (m)."""
        return (cell[0] * self.resolution_m, cell[1] * self.resolution_m)

    def update_obstacles(self, obstacle_points: Sequence[Tuple[float, float]]) -> None:
        """Mark detected obstacle world points as occupied in the SLAM map."""
        for ox, oy in obstacle_points:
            self.occupied.add(self.to_cell(ox, oy))


class Navigator:
    """Coordinates SLAM mapping, A* path planning, tri-mode selection, and search patterns."""

    def __init__(self, slam_grid: Optional[SlamOccupancyGrid] = None, safety_margin_m: float = 0.8) -> None:
        """Initialize the autonomous navigator with a SLAM map and collision margin."""
        if safety_margin_m <= 0:
            raise ValueError("safety_margin_m must be positive.")
        self.slam = slam_grid or SlamOccupancyGrid()
        self.safety_margin_m = safety_margin_m
        self.waypoints: List[Waypoint] = []
        self.mode: LocomotionMode = LocomotionMode.LOCK_AND_ROLL

    def select_mode(self, state: SensorFusionState) -> LocomotionMode:
        """Choose optimal locomotion mode from terrain roughness, pit drops, and hazards."""
        if state.water_detected or state.depth_drop_m > 0.65:
            self.mode = LocomotionMode.TRANSFORM_AND_FLY
        elif state.terrain_roughness >= 0.45 or state.lidar_min_dist_m < self.safety_margin_m:
            self.mode = LocomotionMode.CRAWL
        else:
            self.mode = LocomotionMode.LOCK_AND_ROLL
        return self.mode

    def plan_path(self, start: Tuple[float, float], goal: Tuple[float, float], max_iters: int = 2000) -> List[Waypoint]:
        """Plan an obstacle-avoiding path on the SLAM grid using A* search."""
        start_c, goal_c = self.slam.to_cell(*start), self.slam.to_cell(*goal)
        if goal_c in self.slam.occupied:
            raise ValueError("Goal location lies inside a known SLAM obstacle.")
        open_heap: List[Tuple[float, Tuple[int, int]]] = [(0.0, start_c)]
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {start_c: 0.0}
        neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1))
        for _ in range(max_iters):
            if not open_heap:
                break
            _, current = heapq.heappop(open_heap)
            if current == goal_c:
                return self._reconstruct_path(came_from, current)
            for dx, dy in neighbors:
                nxt = (current[0] + dx, current[1] + dy)
                if nxt in self.slam.occupied:
                    continue
                tentative = g_score[current] + math.hypot(dx, dy)
                if tentative < g_score.get(nxt, float("inf")):
                    came_from[nxt] = current
                    g_score[nxt] = tentative
                    heapq.heappush(open_heap, (tentative + math.hypot(goal_c[0] - nxt[0], goal_c[1] - nxt[1]), nxt))
        raise RuntimeError("A* failed to find a collision-free path within iteration budget.")

    def _reconstruct_path(
        self, came_from: Dict[Tuple[int, int], Tuple[int, int]], current: Tuple[int, int]
    ) -> List[Waypoint]:
        """Convert grid parent pointers back into ordered world Waypoints."""
        path = [Waypoint(*self.slam.to_world(current))]
        while current in came_from:
            current = came_from[current]
            path.append(Waypoint(*self.slam.to_world(current)))
        path.reverse()
        return path

    def step_waypoint_following(
        self, state: SensorFusionState, tolerance_m: float = 0.35
    ) -> Dict[str, float | str | bool]:
        """Compute velocity/heading command toward the active waypoint with obstacle avoidance."""
        mode = self.select_mode(state)
        if not self.waypoints:
            return {"mode": mode.value, "vx": 0.0, "vy": 0.0, "yaw_rate": 0.0, "arrived": True}
        target = self.waypoints[0]
        dx, dy = target.x - state.position[0], target.y - state.position[1]
        dist = math.hypot(dx, dy)
        if dist <= tolerance_m:
            self.waypoints.pop(0)
            return {"mode": mode.value, "vx": 0.0, "vy": 0.0, "yaw_rate": 0.0, "arrived": not self.waypoints}
        desired_yaw = math.atan2(dy, dx)
        yaw_err = math.atan2(math.sin(desired_yaw - state.heading_rad), math.cos(desired_yaw - state.heading_rad))
        speed = 0.25 if state.lidar_min_dist_m < self.safety_margin_m else min(1.0, dist)
        avoid_vy = -0.4 if state.lidar_min_dist_m < self.safety_margin_m else 0.0
        return {
            "mode": mode.value,
            "vx": round(speed, 3),
            "vy": avoid_vy,
            "yaw_rate": round(yaw_err, 3),
            "arrived": False,
        }

    @staticmethod
    def generate_rescue_search_pattern(
        origin: Tuple[float, float], width_m: float, length_m: float, lane_spacing_m: float = 2.0
    ) -> List[Waypoint]:
        """Generate a lawnmower sweep pattern for systematic underground rescue searches."""
        if width_m <= 0 or length_m <= 0 or lane_spacing_m <= 0:
            raise ValueError("Search area dimensions and lane spacing must be positive.")
        lanes = max(1, int(math.floor(width_m / lane_spacing_m)) + 1)
        pattern: List[Waypoint] = []
        ox, oy = origin
        for idx in range(lanes):
            y = oy + min(width_m, idx * lane_spacing_m)
            x_pair = (ox, ox + length_m) if idx % 2 == 0 else (ox + length_m, ox)
            pattern.append(Waypoint(x_pair[0], y))
            pattern.append(Waypoint(x_pair[1], y))
        return pattern
