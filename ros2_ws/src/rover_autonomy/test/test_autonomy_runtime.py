"""Tests of the ROS 2 runtime without a simulator: message conversion, implementation loading and the safety behaviour
(missing / stale / invalid data, exceptions, shutdown) with in-process fake sensors. Needs rclpy (run in the container)."""

import math
import time
from pathlib import Path

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist                       # noqa: E402
from nav_msgs.msg import Odometry                         # noqa: E402
from rclpy.executors import SingleThreadedExecutor        # noqa: E402
from rclpy.parameter import Parameter                     # noqa: E402
from rclpy.qos import qos_profile_sensor_data             # noqa: E402
from sensor_msgs.msg import Image, LaserScan              # noqa: E402

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData   # noqa: E402
from rover_autonomy import autonomy_runtime as rt         # noqa: E402

RATE_HZ = 50.0


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


# --- conversion ---------------------------------------------------------------------------------------------
def make_scan_msg(ranges, sec=5, nanosec=250_000_000):
    m = LaserScan()
    m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id = sec, nanosec, 'lidar_link'
    m.angle_min, m.angle_increment, m.range_min, m.range_max = -math.pi / 2, math.pi / 180, 0.1, 8.0
    m.ranges = [float(r) for r in ranges]
    return m


def test_lidar_conversion_keeps_raw_ranges_and_stamp():
    scan = rt.lidar_scan_from_msg(make_scan_msg([1.0, math.inf, math.nan, 9.0]))
    assert scan.stamp_s == pytest.approx(5.25) and scan.frame_id == 'lidar_link'
    assert list(scan.valid) == [True, False, False, False]
    assert np.isinf(scan.ranges_m[1]) and np.isnan(scan.ranges_m[2])


def make_image_msg(encoding='rgb8', width=4, height=3, pad=0):
    m = Image()
    m.encoding, m.width, m.height = encoding, width, height
    m.step = width * 3 + pad
    data = np.zeros((height, m.step), np.uint8)
    data[:, 0:width * 3:3] = 10      # first channel
    data[:, 1:width * 3:3] = 20
    data[:, 2:width * 3:3] = 30
    m.data = data.tobytes()
    return m


def test_image_conversion_rgb_bgr_and_row_padding():
    rgb = rt.camera_image_from_msg(make_image_msg('rgb8')).rgb
    assert rgb.shape == (3, 4, 3) and tuple(rgb[0, 0]) == (10, 20, 30) and rgb.dtype == np.uint8
    assert tuple(rt.camera_image_from_msg(make_image_msg('bgr8')).rgb[0, 0]) == (30, 20, 10)      # converted to RGB
    padded = rt.camera_image_from_msg(make_image_msg('rgb8', pad=5)).rgb
    assert padded.shape == (3, 4, 3) and tuple(padded[2, 3]) == (10, 20, 30)
    assert padded.flags.writeable and padded.flags['C_CONTIGUOUS']


def test_image_with_unsupported_encoding_is_rejected():
    with pytest.raises(ValueError):
        rt.camera_image_from_msg(make_image_msg('mono8'))


def test_odometry_yaw_and_velocity_conversion():
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = 1.0, -2.0
    yaw = 0.7
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.twist.twist.linear.x, m.twist.twist.angular.z = 0.3, -0.2
    o = rt.odometry_from_msg(m)
    assert (o.x_m, o.y_m, o.linear_mps, o.angular_radps) == (1.0, -2.0, 0.3, -0.2) and o.yaw_rad == pytest.approx(yaw)


# --- implementation loading -------------------------------------------------------------------------------------
GOOD = """
from rover_autonomy.autonomy_interface import AutonomyBase, MotionCommand
class Mine(AutonomyBase):
    required_sensors = ("lidar", "odometry")
    def step(self, sensors):
        return MotionCommand(0.1, 0.0)
"""


def write(tmp_path, name, text):
    p = tmp_path / name
    p.write_text(text)
    return str(p)


def test_load_shipped_template_and_examples_by_module_name():
    for module in ('rover_autonomy.autonomy_implementation', 'rover_autonomy.examples.lidar_report',
                   'rover_autonomy.examples.camera_report', 'rover_autonomy.examples.drive_forward_and_stop'):
        assert isinstance(rt.load_implementation(module), AutonomyBase)


def test_load_from_file_with_and_without_class_name(tmp_path):
    path = write(tmp_path, 'mine.py', GOOD)
    assert type(rt.load_implementation(path)).__name__ == 'Mine'
    assert type(rt.load_implementation(path + ':Mine')).__name__ == 'Mine'


@pytest.mark.parametrize('text, message', [
    ('x = 1\n', 'exactly one subclass'),
    (GOOD + GOOD.replace('Mine', 'Other'), 'exactly one subclass'),
    ('def broken(:\n', 'cannot import'),
    (GOOD.replace('"odometry"', '"gps"'), 'unknown names'),
    (GOOD.replace('class Mine(AutonomyBase):', 'class Mine(AutonomyBase):\n    def __init__(self):\n        raise RuntimeError("boom")'), 'boom'),
])
def test_load_errors_are_explained(tmp_path, text, message):
    with pytest.raises(rt.ImplementationError, match=message):
        rt.load_implementation(write(tmp_path, 'bad.py', text))


def test_load_missing_file_and_missing_class(tmp_path):
    with pytest.raises(rt.ImplementationError, match='not found'):
        rt.load_implementation(str(tmp_path / 'nope.py'))
    with pytest.raises(rt.ImplementationError, match='no class'):
        rt.load_implementation(write(tmp_path, 'm.py', GOOD) + ':Missing')


# --- shipped starting implementation and examples (independent of ROS and Gazebo) ----------------------------------
def make_sensors(time_s=0.0, lidar=True):
    scan = rt.lidar_scan_from_msg(make_scan_msg([2.0] * 181)) if lidar else None
    return SensorData(time_s=time_s, lidar=scan, lidar_age_s=0.0 if lidar else None)


def test_starting_implementation_stays_stationary():
    impl = rt.load_implementation('rover_autonomy.autonomy_implementation')
    impl.on_start()
    assert all(impl.step(make_sensors(t)) == STOP for t in np.arange(0.0, 5.0, 0.05))


def test_lidar_example_reports_and_stays_stopped():
    impl = rt.load_implementation('rover_autonomy.examples.lidar_report')
    lines = []
    impl.log = lines.append
    impl.on_start()
    assert impl.step(make_sensors(0.0)) == STOP and impl.step(make_sensors(0.5)) == STOP and impl.step(make_sensors(1.1)) == STOP
    assert len(lines) == 2 and 'LiDAR: 181 rays, 181 valid' in lines[0] and '2.00 m' in lines[0]


def test_camera_example_reports_and_saves_a_picture(tmp_path, monkeypatch):
    cv2 = pytest.importorskip('cv2')
    saved = []
    monkeypatch.setattr(cv2, 'imwrite', lambda path, img: saved.append((path, img.shape)) or True)
    impl = rt.load_implementation('rover_autonomy.examples.camera_report')
    lines = []
    impl.log = lines.append
    impl.on_start()
    cam = rt.camera_image_from_msg(make_image_msg(width=320, height=240))
    assert impl.step(SensorData(time_s=0.0, camera=cam, camera_age_s=0.0)) == STOP
    assert saved == [('/tmp/front_camera.png', (240, 320, 3))] and 'camera: 320x240' in lines[0]


def test_motion_example_generates_forward_pause_turn_stop_without_sensors():
    impl = rt.load_implementation('rover_autonomy.examples.drive_forward_and_stop')
    assert impl.required_sensors == ()
    impl.on_start()
    cmds = [impl.step(SensorData(time_s=10.0 + t)) for t in np.arange(0.0, 8.0, 0.1)]
    assert cmds[0] == MotionCommand(0.2, 0.0) and cmds[25] == STOP            # forward, then pause
    assert cmds[45] == MotionCommand(0.0, 0.5) and cmds[-1] == STOP           # turn left, then stop
    assert all(abs(c.linear_mps) <= 0.2 and abs(c.angular_radps) <= 0.5 for c in cmds)


# --- runtime behaviour with fake sensors ------------------------------------------------------------------------
class Scripted(AutonomyBase):
    """Implementation whose behaviour the test controls."""
    required_sensors = ('lidar',)

    def __init__(self):
        self.mode = 'drive'
        self.steps = 0
        self.stopped = False

    def step(self, sensors):
        self.steps += 1
        if self.mode == 'raise':
            raise ZeroDivisionError('bug in user code')
        return {'drive': MotionCommand(0.4, 0.0), 'none': None, 'nan': MotionCommand(math.nan, 0.0),
                'huge': MotionCommand(9.0, 9.0), 'tuple': (0.1, 0.1)}[self.mode]

    def on_stop(self):
        self.stopped = True


class Rig:
    """Runtime under test plus a fake sensor publisher and a /cmd_vel recorder in one executor."""

    def __init__(self, impl, **params):
        overrides = [Parameter('control_rate_hz', value=RATE_HZ)] + [Parameter(k, value=v) for k, v in params.items()]
        self.runtime = rt.AutonomyRuntime(implementation=impl, parameter_overrides=overrides)
        self.fake = rclpy.create_node('fake_sensors')
        self.scan_pub = self.fake.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.cmds = []
        self.fake.create_subscription(Twist, '/cmd_vel', lambda m: self.cmds.append((time.monotonic(), m.linear.x, m.angular.z)), 10)
        self.exec_runtime = SingleThreadedExecutor()
        self.exec_fake = SingleThreadedExecutor()
        self.exec_runtime.add_node(self.runtime)
        self.exec_fake.add_node(self.fake)

    def run(self, seconds, publish_scan=True):
        end = time.monotonic() + seconds
        next_scan = 0.0
        while time.monotonic() < end:
            if publish_scan and time.monotonic() >= next_scan:
                self.scan_pub.publish(make_scan_msg([3.0] * 181))
                next_scan = time.monotonic() + 0.1
            self.exec_runtime.spin_once(timeout_sec=0.005)
            self.exec_fake.spin_once(timeout_sec=0.005)

    def run_until(self, condition, timeout_s=10.0):
        """Run until ``condition()`` holds (robust against a loaded machine) or fail after ``timeout_s``."""
        end = time.monotonic() + timeout_s
        while not condition():
            assert time.monotonic() < end, 'condition not reached in time'
            self.run(0.1)

    def last(self):
        return self.cmds[-1][1:] if self.cmds else None

    def close(self):
        self.exec_runtime.shutdown()
        self.exec_fake.shutdown()
        self.runtime.destroy_node()
        self.fake.destroy_node()


@pytest.fixture
def rig():
    made = []

    def factory(impl=None, **params):
        r = Rig(impl or Scripted(), **params)
        made.append(r)
        return r
    yield factory
    for r in made:
        r.close()


def test_rover_stays_stopped_and_step_is_not_called_without_sensor_data(rig):
    r = rig()
    r.run(0.6, publish_scan=False)
    assert r.runtime.impl.steps == 0 and r.cmds and all(v == 0.0 and w == 0.0 for _, v, w in r.cmds)


def test_commands_are_published_unmodified_with_fresh_data(rig):
    """The runtime neither clamps nor ramps: the drive controller does that for every command source."""
    r = rig()
    r.run_until(lambda: r.runtime.impl.steps > 10)
    assert all(c[1:] == (0.4, 0.0) for c in r.cmds[-10:])
    r.runtime.impl.mode = 'huge'
    r.run_until(lambda: r.last() == (9.0, 9.0))                                           # passed on, reported in the log


def test_stale_lidar_stops_the_rover(rig):
    r = rig(sensor_timeout_s=0.3)
    r.run_until(lambda: r.last() == (0.4, 0.0))
    steps_before = r.runtime.impl.steps
    r.run(1.0, publish_scan=False)                                                        # sensor stops publishing
    assert r.last() == (0.0, 0.0)
    assert r.runtime.impl.steps <= steps_before + int(0.4 * RATE_HZ)                      # step() stops being called


def test_recovery_after_stale_data(rig):
    r = rig(sensor_timeout_s=0.3)
    r.run(0.5)
    r.run(1.5, publish_scan=False)                  # detected after 0.3 s, then the stop is commanded
    assert r.last() == (0.0, 0.0)
    r.run(1.0)
    assert r.last()[0] > 0.0


@pytest.mark.parametrize('mode', ['none', 'nan', 'tuple', 'raise'])
def test_invalid_commands_and_exceptions_stop_the_rover_and_the_runtime_survives(rig, mode):
    r = rig()
    r.run(0.6)                                    # drive first
    assert r.last()[0] > 0.0
    r.runtime.impl.mode = mode
    r.run(2.0)
    assert r.last() == (0.0, 0.0)
    r.runtime.impl.mode = 'drive'
    r.run(0.6)
    assert r.last()[0] > 0.0                      # recovers when the implementation behaves again


def test_log_helper_may_report_different_severities(rig):
    """rclpy raises if one logging call site is used with two severities; the helper must not do that."""
    r = rig()
    for level in ('warn', 'error', 'info', 'warn'):
        r.runtime._log_every(f'k_{level}_{time.monotonic()}', 0.0, level, 'message')


def test_required_sensor_that_never_arrives_blocks_step(rig):
    class NeedsCamera(Scripted):
        required_sensors = ('camera',)
    r = rig(NeedsCamera())
    r.run(0.6)                                    # lidar arrives, camera never does
    assert r.runtime.impl.steps == 0 and r.last() == (0.0, 0.0)


def test_shutdown_calls_on_stop_and_ends_with_a_zero_command(rig):
    r = rig(sensor_timeout_s=5.0)
    r.run_until(lambda: r.last() == (0.4, 0.0))
    r.runtime.shutdown()
    r.run(0.2, publish_scan=False)
    assert r.runtime.impl.stopped and r.last() == (0.0, 0.0)
    r.run(0.5, publish_scan=False)
    assert r.last() == (0.0, 0.0)                     # the control loop no longer publishes after shutdown


def test_main_reports_a_bad_implementation_and_exits_with_an_error(tmp_path, capsys):
    rclpy.shutdown()                                  # main() initialises ROS itself
    try:
        rc = rt.main(['--ros-args', '-p', f'implementation:={tmp_path}/missing.py'])
    finally:
        rclpy.init()
    assert rc == 2 and 'not found' in capsys.readouterr().err


def test_sensor_data_before_the_simulation_clock_runs_is_ignored(rig):
    """With use_sim_time the node clock reads 0 until the first /clock message; data stamped as arriving at 0 would look
    stale for the rest of the run (seen as 'camera data is stale (82 s old)' at startup)."""
    r = rig()
    r.runtime._now_s = lambda: 0.0
    r.run(0.4)
    assert r.runtime._received_at['lidar'] is None and not r.cmds and r.runtime.impl.steps == 0
