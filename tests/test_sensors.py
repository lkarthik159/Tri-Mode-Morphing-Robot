"""Unit tests for sensor modules: LiDAR, RGB-D depth, mmWave radar, and gas array."""

import pytest


def test_lidar_data_processing(mock_sensor_hardware, sample_lidar_scan):
    """LiDAR processor filters invalid rays and finds minimum front clearance."""
    lidar_mod = pytest.importorskip("lidar_sensor")
    processor = lidar_mod.LidarProcessor()

    scan_with_noise = sample_lidar_scan + [{"angle_deg": 180.0, "distance_m": 0.0, "quality": 0}]
    result = processor.process_scan(scan_with_noise)

    assert result["valid_rays"] == 72
    assert result["min_distance_m"] == pytest.approx(0.85)
    assert result["front_blocked"] is True


def test_depth_sensor_frame_processing(mock_sensor_hardware, sample_depth_frame):
    """Depth processor detects near obstacles and rejects invalid zero readings."""
    depth_mod = pytest.importorskip("depth_sensor")
    processor = depth_mod.DepthProcessor(obstacle_threshold_m=1.5)

    sample_depth_frame[0][0] = 0.0  # Invalid drop-out pixel
    metrics = processor.process_frame(sample_depth_frame)

    assert metrics["min_distance_m"] == pytest.approx(1.1)
    assert metrics["obstacle_detected"] is True
    assert 0.0 <= metrics["valid_ratio"] < 1.0


def test_mmwave_detection_parsing(mock_sensor_hardware, sample_mmwave_packet):
    """mmWave parser extracts survivor vitals when locked and clears when absent."""
    mmwave_mod = pytest.importorskip("mmwave_radar")
    radar = mmwave_mod.MmWaveRadar()

    locked = radar.parse_packet(sample_mmwave_packet)
    assert locked["survivor_locked"] is True
    assert locked["distance_m"] == pytest.approx(2.45)
    assert 40.0 <= locked["heart_rate_bpm"] <= 180.0
    assert 6.0 <= locked["breath_rate_rpm"] <= 40.0

    empty = radar.parse_packet({"detected": False, "distance_m": 0.0, "heart_rate_bpm": 0.0, "breath_rate_rpm": 0.0})
    assert empty["survivor_locked"] is False


@pytest.mark.parametrize(
    "override,expected_alert",
    [
        ({}, "SAFE"),
        ({"ch4_lel": 2.2}, "CH4_HAZARD"),
        ({"co_ppm": 45.0}, "CO_TOXIC"),
        ({"h2s_ppm": 12.0}, "H2S_TOXIC"),
        ({"o2_pct": 18.5}, "O2_LOW"),
    ],
)
def test_gas_sensor_thresholds(mock_sensor_hardware, safe_gas_reading, override, expected_alert):
    """Multi-gas monitor flags CH4, CO, H2S, and O2 depletion beyond safe limits."""
    gas_mod = pytest.importorskip("gas_sensor")
    monitor = gas_mod.GasMonitor()

    reading = {**safe_gas_reading, **override}
    status = monitor.evaluate(reading)

    assert status["alert"] == expected_alert
    assert status["is_safe"] is (expected_alert == "SAFE")


def test_sensor_hardware_mock_init(mock_sensor_hardware):
    """Sensor wrappers initialize cleanly against mocked hardware drivers."""
    lidar_mod = pytest.importorskip("lidar_sensor")
    gas_mod = pytest.importorskip("gas_sensor")
    assert lidar_mod.LidarProcessor() is not None
    assert gas_mod.GasMonitor() is not None
