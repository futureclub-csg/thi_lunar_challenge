"""Contract tests of the autonomy interface (pure Python: no ROS, no simulator)."""

import math
from pathlib import Path

import numpy as np
import pytest

from rover_autonomy.autonomy_interface import (
    ROVER_LIMITS, STOP, AutonomyBase, BeaconSignal, CameraCalibration, CameraImage, LidarScan, MotionCommand, RoverLimits, SensorData,
    validate_command)


def make_scan(ranges, angle_min=-math.pi / 2, increment=math.pi / 180, rmin=0.1, rmax=8.0):
    return LidarScan(stamp_s=1.0, frame_id='lidar_link', angle_min_rad=angle_min, angle_increment_rad=increment,
                     range_min_m=rmin, range_max_m=rmax, ranges_m=np.array(ranges, dtype=np.float64))


# --- LiDAR measurements ---------------------------------------------------------------------------------
def test_angles_follow_ray_index():
    scan = make_scan([1.0] * 181)
    assert scan.angles_rad[0] == pytest.approx(-math.pi / 2) and scan.angles_rad[90] == pytest.approx(0.0)
    assert scan.angles_rad[-1] == pytest.approx(math.pi / 2)


def test_valid_marks_inf_nan_and_out_of_range_but_keeps_raw_data():
    raw = [math.inf, math.nan, 0.05, 0.1, 3.0, 8.0, 8.5, -1.0]
    scan = make_scan(raw)
    assert list(scan.valid) == [False, False, False, True, True, True, False, False]
    assert np.isnan(scan.ranges_m[1]) and np.isinf(scan.ranges_m[0]) and len(scan.ranges_m) == len(raw)   # nothing discarded
    angles, ranges = scan.valid_points()
    assert list(ranges) == [0.1, 3.0, 8.0] and len(angles) == 3


def test_nearest_in_sector_uses_only_valid_returns():
    ranges = [math.inf] * 181
    ranges[90] = 2.0       # straight ahead
    ranges[100] = 1.0      # 10 deg left
    ranges[10] = 0.5       # 80 deg right
    ranges[95] = math.nan
    scan = make_scan(ranges)
    r, a = scan.nearest(math.radians(-15), math.radians(15))
    assert (r, math.degrees(a)) == (1.0, pytest.approx(10.0))
    assert scan.nearest(math.radians(20), math.radians(60)) is None
    assert scan.nearest(-math.pi / 2, math.pi / 2)[0] == 0.5


def test_points_xy_use_x_forward_y_left():
    scan = make_scan([1.0, 1.0, 1.0], angle_min=-math.pi / 2, increment=math.pi / 2)
    xy = scan.points_xy_m()
    assert xy.shape == (3, 2)
    assert xy[0] == pytest.approx([0.0, -1.0], abs=1e-12)    # right
    assert xy[1] == pytest.approx([1.0, 0.0], abs=1e-12)     # ahead
    assert xy[2] == pytest.approx([0.0, 1.0], abs=1e-12)     # left


def test_all_invalid_scan_is_handled():
    scan = make_scan([math.inf] * 5)
    assert scan.nearest(-math.pi, math.pi) is None and scan.points_xy_m().shape == (0, 2)


def test_camera_image_shape_accessors():
    img = CameraImage(stamp_s=0.0, frame_id='front_camera_link', rgb=np.zeros((240, 320, 3), np.uint8))
    assert (img.width, img.height) == (320, 240)


# --- beacon and calibration ------------------------------------------------------------------------------
def test_beacon_signal_without_bearing_is_unavailable():
    assert BeaconSignal(0.0, 0.3).available and not BeaconSignal(0.0, None).available


def test_camera_calibration_matrix_is_the_opencv_camera_matrix():
    k = CameraCalibration(width=320, height=240, fx=277.0, fy=278.0, cx=160.0, cy=120.0).matrix
    assert k.tolist() == [[277.0, 0.0, 160.0], [0.0, 278.0, 120.0], [0.0, 0.0, 1.0]]


def test_new_sensor_fields_default_to_not_received():
    data = SensorData(time_s=1.0)
    assert data.beacon is None and data.beacon_age_s is None and data.camera_calibration is None and data.target_reached is False


# --- command validation --------------------------------------------------------------------------------
def test_command_within_limits_passes_unchanged():
    out, issue = validate_command(MotionCommand(0.3, -0.4))
    assert out == MotionCommand(0.3, -0.4) and issue is None


def test_command_beyond_the_limits_is_reported_but_not_modified():
    """Clamping is the drive controller's job (single enforcement point), so the command is not altered here."""
    cmd = MotionCommand(5.0, -9.0)
    out, issue = validate_command(cmd)
    assert out == cmd and 'drive controller' in issue


@pytest.mark.parametrize('bad', [None, (0.1, 0.0), 0.2, 'go', MotionCommand(math.nan, 0.0), MotionCommand(0.0, math.inf)])
def test_invalid_commands_stop_the_rover(bad):
    out, issue = validate_command(bad)
    assert out == STOP and issue


def test_custom_limits_are_respected():
    assert validate_command(MotionCommand(0.6, 0.0), RoverLimits(max_linear_mps=0.2))[1] is not None
    assert validate_command(MotionCommand(0.2, 0.0), RoverLimits(max_linear_mps=0.2))[1] is None


# --- base class and shipped files ---------------------------------------------------------------------------
def test_base_class_is_stationary_and_requires_lidar():
    impl = AutonomyBase()
    assert impl.step(SensorData(time_s=0.0)) == STOP and impl.required_sensors == ('lidar',)


def test_rover_limits_match_the_drive_controller_configuration():
    """The drive controller yaml is authoritative and enforces the limits; the interface mirrors them for implementations."""
    yaml = pytest.importorskip('yaml')
    path = Path(__file__).resolve().parents[2] / 'rover_gazebo' / 'config' / 'rover_controllers.yaml'
    if not path.is_file():
        pytest.skip('rover_gazebo sources not available')
    cfg = yaml.safe_load(path.read_text())['diff_drive_controller']['ros__parameters']
    assert cfg['linear.x.max_velocity'] == ROVER_LIMITS.max_linear_mps == -cfg['linear.x.min_velocity']
    assert cfg['angular.z.max_velocity'] == ROVER_LIMITS.max_angular_radps == -cfg['angular.z.min_velocity']
    assert cfg['linear.x.has_acceleration_limits'] is True
    assert cfg['linear.x.max_acceleration'] == ROVER_LIMITS.max_linear_accel_mps2 == -cfg['linear.x.min_acceleration']
