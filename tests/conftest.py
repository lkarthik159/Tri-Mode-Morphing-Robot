"""Shared pytest fixtures for Astra Quad Tri-Mode Morphing Robot tests."""

from unittest.mock import MagicMock, patch
import sys
import pytest


@pytest.fixture
def robot_config():
    """Return kinematic and hardware constants matching Astra Quad specs."""
    return {
        "l_coxa": 0.42,
        "l_femur": 0.78,
        "l_tibia": 0.96,
        "max_coxa_yaw_deg": 15.0,
        "servo_min_deg": 0.0,
        "servo_max_deg": 180.0,
        "pca_addresses": (0x40, 0x41),
        "legs": {
            "FR": {"walk_deg": 48.0, "fly_deg": 60.0, "tripod": 0, "ripple": 0, "wave": 0},
            "MR": {"walk_deg": 0.0, "fly_deg": 0.0, "tripod": 1, "ripple": 1, "wave": 1},
            "RR": {"walk_deg": -48.0, "fly_deg": -60.0, "tripod": 0, "ripple": 2, "wave": 2},
            "FL": {"walk_deg": 132.0, "fly_deg": 120.0, "tripod": 1, "ripple": 2, "wave": 3},
            "ML": {"walk_deg": 180.0, "fly_deg": 180.0, "tripod": 0, "ripple": 0, "wave": 4},
            "RL": {"walk_deg": -132.0, "fly_deg": -120.0, "tripod": 1, "ripple": 1, "wave": 5},
        },
        "gas_thresholds": {
            "ch4_lel_max": 1.8,
            "co_ppm_max": 35.0,
            "h2s_ppm_max": 10.0,
            "o2_pct_min": 19.5,
        },
    }


@pytest.fixture
def mock_pca9685():
    """Mock dual PCA9685 16-channel I2C PWM drivers (0x40 and 0x41)."""
    def _make_board(address):
        board = MagicMock(name=f"PCA9685_{hex(address)}")
        board.address = address
        board.frequency = 50
        board.channels = [MagicMock(duty_cycle=0, angle=90.0) for _ in range(16)]
        return board

    boards = {0x40: _make_board(0x40), 0x41: _make_board(0x41)}
    mock_pca_mod = MagicMock()
    mock_pca_mod.PCA9685.side_effect = lambda i2c, address=0x40: boards[address]

    with patch.dict(sys.modules, {
        "board": MagicMock(),
        "busio": MagicMock(),
        "smbus2": MagicMock(),
        "adafruit_pca9685": mock_pca_mod,
    }):
        yield boards


@pytest.fixture
def mock_sensor_hardware():
    """Patch hardware sensor SDK modules for offline unit testing."""
    with patch.dict(sys.modules, {
        "rplidar": MagicMock(),
        "pyrealsense2": MagicMock(),
        "serial": MagicMock(),
        "smbus2": MagicMock(),
    }):
        yield


@pytest.fixture
def sample_lidar_scan():
    """Return a 72-ray (5 deg step) 360-degree LiDAR scan in meters."""
    distances = [4.5] * 72
    distances[0] = 0.85   # Front obstacle
    distances[1] = 0.92
    distances[71] = 0.95
    return [{"angle_deg": i * 5.0, "distance_m": d, "quality": 15} for i, d in enumerate(distances)]


@pytest.fixture
def sample_depth_frame():
    """Return a 10x20 depth frame in meters with a near obstacle and floor drop."""
    frame = [[2.5 for _ in range(20)] for _ in range(10)]
    for r in range(4, 7):
        for c in range(8, 12):
            frame[r][c] = 1.1
    return frame


@pytest.fixture
def sample_mmwave_packet():
    """Return a valid TI IWR1443 60 GHz mmWave survivor detection payload."""
    return {
        "detected": True,
        "distance_m": 2.45,
        "heart_rate_bpm": 74.0,
        "breath_rate_rpm": 15.0,
        "snr_db": 18.2,
    }


@pytest.fixture
def safe_gas_reading():
    """Return baseline safe underground mine gas concentrations."""
    return {"ch4_lel": 0.1, "co_ppm": 2.0, "h2s_ppm": 0.1, "o2_pct": 20.9}


@pytest.fixture
def sample_occupancy_grid():
    """Return an 8x8 2D grid (0=free, 1=obstacle) for path planning tests."""
    grid = [[0] * 8 for _ in range(8)]
    for row in range(2, 6):
        grid[row][3] = 1
    return grid


@pytest.fixture
def sample_waypoints():
    """Return sequential (x, y) rescue mission waypoints."""
    return [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0), (4.0, 4.0)]
