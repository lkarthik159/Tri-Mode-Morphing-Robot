"""Unit tests for navigation: path planning, mode selection, avoidance, waypoints."""

import pytest

navigation = pytest.importorskip("navigation")


def test_path_planning_avoids_obstacles(sample_occupancy_grid):
    """Planner finds a continuous obstacle-free path around the wall."""
    planner = navigation.PathPlanner(sample_occupancy_grid)
    path = planner.plan(start=(4, 1), goal=(4, 6))

    assert len(path) > 2
    assert path[0] == (4, 1)
    assert path[-1] == (4, 6)
    assert all(sample_occupancy_grid[r][c] == 0 for r, c in path)


def test_path_planning_blocked_goal_returns_empty(sample_occupancy_grid):
    """Planner returns an empty path when the target cell is occupied."""
    planner = navigation.PathPlanner(sample_occupancy_grid)
    assert planner.plan(start=(0, 0), goal=(3, 3)) == []


@pytest.mark.parametrize(
    "terrain,expected_mode",
    [
        ({"flat_corridor": True, "rubble": False, "flooded_pit": False}, "roll"),
        ({"flat_corridor": False, "rubble": True, "flooded_pit": False}, "crawl"),
        ({"flat_corridor": False, "rubble": False, "flooded_pit": True}, "fly"),
    ],
)
def test_mode_selection_logic(terrain, expected_mode):
    """Mode selector chooses Lock & Roll, Crawl, or Fly based on terrain."""
    selector = navigation.ModeSelector()
    assert selector.select_mode(terrain) == expected_mode


@pytest.mark.parametrize(
    "distances,expected_action",
    [
        ({"front": 3.5, "left": 2.5, "right": 2.5}, "forward"),
        ({"front": 0.9, "left": 2.8, "right": 1.1}, "turn_left"),
        ({"front": 0.9, "left": 1.0, "right": 2.9}, "turn_right"),
        ({"front": 0.6, "left": 0.7, "right": 0.7}, "stop"),
    ],
)
def test_obstacle_avoidance_decisions(distances, expected_action):
    """Avoidance controller picks forward, turn, or stop from ultrasonic pods."""
    avoider = navigation.ObstacleAvoider(safe_distance_m=1.2)
    decision = avoider.decide(distances)
    assert decision["action"] == expected_action


def test_waypoint_following(sample_waypoints):
    """Waypoint follower computes steering and advances upon reaching targets."""
    follower = navigation.WaypointFollower(sample_waypoints, tolerance_m=0.25)

    cmd = follower.compute_command(pose=(0.0, 0.0, 0.0))
    assert cmd["linear"] > 0.0
    assert follower.current_index == 0

    follower.compute_command(pose=(0.0, 0.05, 0.0))
    assert follower.current_index == 1
    assert follower.is_complete is False
