"""Unit tests for servo_controller: clamping, 18-DOF IK, gaits, and morph poses."""

import math
import pytest

servo_controller = pytest.importorskip("servo_controller")


@pytest.mark.parametrize("raw,expected", [(-25.0, 0.0), (0.0, 0.0), (90.0, 90.0), (210.0, 180.0)])
def test_servo_angle_clamping(mock_pca9685, raw, expected):
    """Servo angle commands must clamp strictly within [0, 180] degrees."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)
    clamped = ctrl.clamp_angle(raw)
    assert clamped == pytest.approx(expected)
    ctrl.set_servo_angle(leg="FR", joint="coxa", angle_deg=raw)
    assert mock_pca9685[0x40].channels[0].angle == pytest.approx(expected)


@pytest.mark.parametrize("leg_name", ["FR", "MR", "RR", "FL", "ML", "RL"])
def test_ik_calculations_each_leg(mock_pca9685, robot_config, leg_name):
    """Analytical 3-DOF IK produces finite angles within radial sector clamp."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)
    yaw, femur, tibia = ctrl.solve_leg_ik(leg_name, x=1.25, y=-0.85, z=0.15)
    max_yaw_rad = math.radians(robot_config["max_coxa_yaw_deg"])
    assert -max_yaw_rad - 1e-6 <= yaw <= max_yaw_rad + 1e-6
    assert all(math.isfinite(a) for a in (yaw, femur, tibia))
    assert tibia < 0.0


def test_ik_clamps_unreachable_target(mock_pca9685, robot_config):
    """Targets beyond leg reach or +-15 deg sector are safely clamped."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)
    yaw, femur, tibia = ctrl.solve_leg_ik("FR", x=0.40, y=-2.50, z=1.50)
    max_yaw_rad = math.radians(robot_config["max_coxa_yaw_deg"])
    assert abs(yaw) <= max_yaw_rad + 1e-6
    assert all(math.isfinite(a) for a in (yaw, femur, tibia))


@pytest.mark.parametrize("gait,expected_groups", [("tripod", 2), ("ripple", 3), ("wave", 6)])
def test_gait_pattern_generation(mock_pca9685, gait, expected_groups):
    """Tripod, ripple, and wave gaits distribute swing phases across legs."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)
    step = ctrl.generate_gait_step(gait_type=gait, phase=0.25)
    assert len(step) == 6
    swing_legs = [leg for leg, vals in step.items() if vals["lift"] > 0.0]
    stance_legs = [leg for leg, vals in step.items() if vals["lift"] == 0.0]
    assert len(swing_legs) == 6 // expected_groups
    assert len(stance_legs) == 6 - (6 // expected_groups)


def test_mode_switching_poses(mock_pca9685):
    """Crawl, Lock & Roll, and Transform & Fly set distinct safe joint poses."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)

    crawl_pose = ctrl.get_mode_pose("crawl")
    roll_pose = ctrl.get_mode_pose("roll")
    fly_pose = ctrl.get_mode_pose("fly")

    assert crawl_pose["FR"]["femur"] != roll_pose["FR"]["femur"]
    assert roll_pose["MR"]["coxa"] == pytest.approx(0.0)
    # Fly mode locks femurs horizontally (0 deg hard-stop) and spreads FR coxa to +12 deg (60 - 48)
    assert fly_pose["FR"]["femur"] == pytest.approx(0.0)
    assert fly_pose["FR"]["coxa"] == pytest.approx(math.radians(12.0), abs=1e-3)
    assert fly_pose["FR"]["tibia"] < -1.0


def test_pca9685_hardware_updates(mock_pca9685):
    """Applying a full body pose writes PWM updates to mocked PCA9685 boards."""
    ctrl = servo_controller.ServoController(pca_boards=mock_pca9685)
    ctrl.set_mode("fly")
    written = [ch.duty_cycle for board in mock_pca9685.values() for ch in board.channels]
    assert any(val > 0 for val in written)
