"""The examples are learning material: each one must run on its own, do what its docstring says and cope with missing data.
They use only the autonomy interface (no ROS), so they are tested with synthetic sensor data."""

import importlib
import math

import numpy as np
import pytest

from rover_autonomy.autonomy_interface import (
    SENSOR_NAMES, STOP, AutonomyBase, BeaconSignal, CameraImage, LidarScan, MotionCommand, Odometry2D, SensorData)

EXAMPLES = ('lidar_report', 'camera_report', 'drive_forward_and_stop', 'drive_while_clear', 'rotate_and_stop', 'beacon_report', 'marker_report')
CONTROL_PERIOD_S = 0.05


def load(name: str) -> AutonomyBase:
    """Instantiate the example class (``drive_forward_and_stop`` -> ``DriveForwardAndStop``) and capture its log lines."""
    module = importlib.import_module(f'rover_autonomy.examples.{name}')
    example = getattr(module, ''.join(word.capitalize() for word in name.split('_')))()
    example.lines = []
    example.log = example.lines.append
    example.on_start()
    return example


def scan(range_m: float, rays: int = 181) -> LidarScan:
    return LidarScan(stamp_s=0.0, frame_id='lidar_link', angle_min_rad=-math.pi / 2, angle_increment_rad=math.pi / (rays - 1),
                     range_min_m=0.1, range_max_m=8.0, ranges_m=np.full(rays, range_m))


@pytest.mark.parametrize('name', EXAMPLES)
def test_every_example_is_a_stationary_or_simple_autonomy_implementation(name):
    example = load(name)
    assert isinstance(example, AutonomyBase) and set(example.required_sensors) <= set(SENSOR_NAMES)


# --- lidar_report ---------------------------------------------------------------------------------------------
def test_lidar_report_describes_the_scan_once_per_second_and_never_drives():
    example = load('lidar_report')
    commands = [example.step(SensorData(time_s=t, lidar=scan(2.0), lidar_age_s=0.0)) for t in (0.0, 0.5, 1.1)]
    assert commands == [STOP] * 3 and len(example.lines) == 2
    assert '181 of 181 rays valid' in example.lines[0] and 'straight ahead: 2.00 m' in example.lines[0]


def test_lidar_report_copes_with_a_scan_without_returns():
    example = load('lidar_report')
    example.step(SensorData(time_s=0.0, lidar=scan(math.inf), lidar_age_s=0.0))
    assert 'no valid returns' in example.lines[0]


# --- camera_report --------------------------------------------------------------------------------------------
def test_camera_report_prints_the_mean_colour_and_saves_one_picture(monkeypatch):
    cv2 = pytest.importorskip('cv2')
    saved = []
    monkeypatch.setattr(cv2, 'imwrite', lambda path, image: saved.append((path, image.shape, tuple(image[0, 0]))) or True)
    example = load('camera_report')
    picture = CameraImage(stamp_s=0.0, frame_id='cam', rgb=np.dstack([np.full((240, 320), c, np.uint8) for c in (200, 100, 50)]))   # R, G, B
    assert example.step(SensorData(time_s=0.0, camera=picture, camera_age_s=0.0)) == STOP
    example.step(SensorData(time_s=0.1, camera=picture, camera_age_s=0.0))
    assert saved == [('/tmp/front_camera.png', (240, 320, 3), (50, 100, 200))], 'saved once, in the blue-green-red order OpenCV expects'
    assert '320 x 240' in example.lines[0] and '(200, 100, 50)' in example.lines[0]


# --- drive_forward_and_stop -----------------------------------------------------------------------------------
def test_drive_forward_for_three_seconds_then_stop_for_good():
    example = load('drive_forward_and_stop')
    assert example.required_sensors == ()
    commands = [example.step(SensorData(time_s=100.0 + step * CONTROL_PERIOD_S)) for step in range(int(5.0 / CONTROL_PERIOD_S))]
    driving = [c for c in commands if c != STOP]
    assert len(driving) == pytest.approx(3.0 / CONTROL_PERIOD_S, abs=1) and all(c == MotionCommand(0.2, 0.0) for c in driving)
    assert commands[-1] == STOP and len(example.lines) == 1


# --- drive_while_clear ----------------------------------------------------------------------------------------
def scan_with_obstacle(range_m: float, bearing_deg: float) -> LidarScan:
    ranges = np.full(181, 8.0)
    ranges[int(round(bearing_deg)) + 90] = range_m                 # one ray per degree, index 90 = straight ahead
    return LidarScan(stamp_s=0.0, frame_id='lidar_link', angle_min_rad=-math.pi / 2, angle_increment_rad=math.pi / 180,
                     range_min_m=0.1, range_max_m=8.0, ranges_m=ranges)


@pytest.mark.parametrize('range_m, bearing_deg, drives', [
    (8.0, 0, True),          # open space
    (3.0, 0, True),          # obstacle ahead but far
    (0.8, 0, False),         # obstacle ahead and close
    (0.8, 15, False),        # inside the path corridor on the left
    (0.8, -15, False),       # inside the path corridor on the right
    (0.8, 60, True),         # close, but beside the path: not in the way
    (0.8, -60, True),
])
def test_drive_while_clear_stops_only_for_obstacles_in_its_path(range_m, bearing_deg, drives):
    command = load('drive_while_clear').step(SensorData(time_s=0.0, lidar=scan_with_obstacle(range_m, bearing_deg), lidar_age_s=0.0))
    assert (command != STOP) == drives
    assert command == STOP or command == MotionCommand(0.3, 0.0)


def test_drive_while_clear_drives_on_when_the_obstacle_goes_away():
    example = load('drive_while_clear')
    blocked = example.step(SensorData(time_s=0.0, lidar=scan_with_obstacle(0.8, 0), lidar_age_s=0.0))
    free = example.step(SensorData(time_s=0.05, lidar=scan(8.0), lidar_age_s=0.0))
    assert blocked == STOP and free.linear_mps > 0.0


# --- rotate_and_stop ------------------------------------------------------------------------------------------
@pytest.mark.parametrize('start_yaw_rad', [0.3, 3.0, -3.0])        # 3.0 and -3.0: the turn crosses the +-180 degree wrap-around
def test_rotate_turns_ninety_degrees_left_and_stops(start_yaw_rad):
    example = load('rotate_and_stop')
    yaw_rad, turned_rad, command = start_yaw_rad, 0.0, None
    for step in range(400):
        odometry = Odometry2D(stamp_s=step * CONTROL_PERIOD_S, x_m=0.0, y_m=0.0, yaw_rad=math.remainder(yaw_rad, 2 * math.pi),
                              linear_mps=0.0, angular_radps=0.0)
        command = example.step(SensorData(time_s=step * CONTROL_PERIOD_S, odometry=odometry, odometry_age_s=0.0))
        if command == STOP:
            break
        assert command.linear_mps == 0.0 and command.angular_radps > 0.0                           # turns left, on the spot
        yaw_rad += command.angular_radps * CONTROL_PERIOD_S
        turned_rad += command.angular_radps * CONTROL_PERIOD_S
    assert command == STOP and math.degrees(turned_rad) == pytest.approx(90.0, abs=5.0)


# --- beacon_report --------------------------------------------------------------------------------------------
def test_beacon_report_says_left_right_and_no_direction():
    example = load('beacon_report')
    example.step(SensorData(time_s=0.0, beacon=BeaconSignal(0.0, math.radians(30)), beacon_age_s=0.0, target_reached=True))
    example.step(SensorData(time_s=1.5, beacon=BeaconSignal(1.5, math.radians(-45)), beacon_age_s=0.0))
    example.step(SensorData(time_s=3.0, beacon=BeaconSignal(3.0, None), beacon_age_s=0.0))
    assert '+30 degrees (left of the nose)' in example.lines[0] and 'True' in example.lines[0]
    assert '-45 degrees (right of the nose)' in example.lines[1]
    assert 'no direction' in example.lines[2]


# --- marker_report --------------------------------------------------------------------------------------------
def camera_image_with_marker(marker_id: int = 7):
    cv2 = pytest.importorskip('cv2')
    marker = cv2.aruco.drawMarker(cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50), marker_id, 60)
    grey = np.full((240, 320), 255, np.uint8)
    grey[90:150, 200:260] = marker
    return CameraImage(stamp_s=0.0, frame_id='cam', rgb=np.dstack([grey] * 3))


def test_marker_report_finds_the_marker_id_size_and_position():
    example = load('marker_report')
    example.step(SensorData(time_s=0.0, camera=camera_image_with_marker(), camera_age_s=0.0))
    width_px = float(example.lines[0].split('about ')[1].split(' pixels')[0])
    assert 'marker 7' in example.lines[0] and 59.0 <= width_px <= 61.0 and 'column 230 of 320' in example.lines[0]


def test_marker_report_says_so_when_no_marker_is_visible():
    example = load('marker_report')
    blank = CameraImage(stamp_s=0.0, frame_id='cam', rgb=np.full((240, 320, 3), 128, np.uint8))
    example.step(SensorData(time_s=0.0, camera=blank, camera_age_s=0.0))
    assert example.lines == ['markers: none visible']
