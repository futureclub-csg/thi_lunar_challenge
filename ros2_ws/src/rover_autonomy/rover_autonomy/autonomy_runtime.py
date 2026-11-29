#!/usr/bin/env python3
"""Autonomy runtime: runs an autonomy implementation on the rover through ROS 2.

Responsibilities (infrastructure only: no obstacle avoidance, no goal logic)
    * subscribe to ``/scan``, ``/front_camera/image_raw``, ``/odom`` and convert the messages to ``SensorData``
    * call ``implementation.step(sensors)`` at a fixed rate and publish the result as ``geometry_msgs/Twist`` on ``/cmd_vel``
    * safety: stop on missing or stale required sensors, invalid commands, exceptions in ``step``; stop on shutdown.
      Velocity and acceleration limits are not applied here: the rover's drive controller enforces them for every command
      source (rover_gazebo/config/rover_controllers.yaml). If this process dies, the motion command gate stops the rover.

Start with ``ros2 launch rover_autonomy autonomy.launch.py`` (or ``scripts/run_autonomy.sh``). Advanced users may
also talk to the documented ROS 2 topics directly; see docs/autonomy_interface.md.
"""

from __future__ import annotations

import importlib
import importlib.util
import inspect
import math
import signal
import sys
import time
import traceback
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, LaserScan

from rover_autonomy.autonomy_interface import (
    SENSOR_NAMES, STOP, AutonomyBase, CameraImage, LidarScan, MotionCommand, Odometry2D, SensorData, validate_command)

DEFAULT_IMPLEMENTATION = 'rover_autonomy.autonomy_implementation'


# --- message conversion (pure functions, tested without a running ROS graph) ---------------------------------------
def _stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def lidar_scan_from_msg(msg: LaserScan) -> LidarScan:
    return LidarScan(
        stamp_s=_stamp_s(msg.header.stamp), frame_id=msg.header.frame_id,
        angle_min_rad=float(msg.angle_min), angle_increment_rad=float(msg.angle_increment),
        range_min_m=float(msg.range_min), range_max_m=float(msg.range_max),
        ranges_m=np.array(msg.ranges, dtype=np.float64))


def camera_image_from_msg(msg: Image) -> CameraImage:
    """Convert ``sensor_msgs/Image`` (``rgb8`` or ``bgr8``) to an RGB uint8 array. Raises ValueError otherwise."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unsupported image encoding {msg.encoding!r} (expected rgb8 or bgr8)')
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    rgb = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        rgb = rgb[:, :, ::-1]
    return CameraImage(stamp_s=_stamp_s(msg.header.stamp), frame_id=msg.header.frame_id, rgb=np.ascontiguousarray(rgb))


def odometry_from_msg(msg: Odometry) -> Odometry2D:
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return Odometry2D(
        stamp_s=_stamp_s(msg.header.stamp), x_m=msg.pose.pose.position.x, y_m=msg.pose.pose.position.y, yaw_rad=yaw,
        linear_mps=msg.twist.twist.linear.x, angular_radps=msg.twist.twist.angular.z)


def twist_from_command(command: MotionCommand) -> Twist:
    msg = Twist()
    msg.linear.x = float(command.linear_mps)
    msg.angular.z = float(command.angular_radps)
    return msg


# --- implementation loading --------------------------------------------------------------------------------------
class ImplementationError(Exception):
    """The autonomy implementation could not be loaded; the message tells the user what to fix."""


def load_implementation(spec: str) -> AutonomyBase:
    """Instantiate an autonomy implementation.

    ``spec`` is a module name (``rover_autonomy.autonomy_implementation``), a Python file path (``/path/my_autonomy.py``),
    optionally followed by ``:ClassName``. Without a class name the single ``AutonomyBase`` subclass defined in that
    module is used.
    """
    target, _, class_name = spec.partition(':')
    try:
        if target.endswith('.py'):
            path = Path(target).expanduser().resolve()
            if not path.is_file():
                raise ImplementationError(f'file not found: {path}')
            module_spec = importlib.util.spec_from_file_location(path.stem, path)
            module = importlib.util.module_from_spec(module_spec)
            sys.modules[path.stem] = module
            module_spec.loader.exec_module(module)
        else:
            module = importlib.import_module(target)
    except ImplementationError:
        raise
    except Exception as exc:  # syntax errors, missing imports, errors at import time
        raise ImplementationError(f'cannot import {target!r}: {type(exc).__name__}: {exc}') from exc

    if class_name:
        cls = getattr(module, class_name, None)
        if cls is None:
            raise ImplementationError(f'{target!r} has no class {class_name!r}')
    else:
        candidates = [c for _, c in inspect.getmembers(module, inspect.isclass)
                      if issubclass(c, AutonomyBase) and c is not AutonomyBase and c.__module__ == module.__name__]
        if len(candidates) != 1:
            raise ImplementationError(
                f'{target!r} must define exactly one subclass of AutonomyBase (found {len(candidates)}); '
                f'select one with "{target}:ClassName"')
        cls = candidates[0]
    try:
        instance = cls()
    except Exception as exc:
        raise ImplementationError(f'{cls.__name__}() raised {type(exc).__name__}: {exc}') from exc
    if not callable(getattr(instance, 'step', None)):
        raise ImplementationError(f'{cls.__name__} has no step(sensors) method')
    unknown = [s for s in getattr(instance, 'required_sensors', ()) if s not in SENSOR_NAMES]
    if unknown:
        raise ImplementationError(f'required_sensors contains unknown names {unknown}; valid: {SENSOR_NAMES}')
    return instance


# --- node ------------------------------------------------------------------------------------------------------------
class AutonomyRuntime(Node):
    def __init__(self, implementation: Optional[AutonomyBase] = None, parameter_overrides=None):
        super().__init__('autonomy_runtime', parameter_overrides=parameter_overrides)
        self.declare_parameter('implementation', DEFAULT_IMPLEMENTATION)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('sensor_timeout_s', 0.5)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('image_topic', '/front_camera/image_raw')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        p = lambda name: self.get_parameter(name).value

        self.sensor_timeout_s = float(p('sensor_timeout_s'))
        self.control_period_s = 1.0 / float(p('control_rate_hz'))
        spec = str(p('implementation'))
        self.impl = implementation if implementation is not None else load_implementation(spec)
        self.impl.log = lambda message: self.get_logger().info(str(message))
        self.required = tuple(getattr(self.impl, 'required_sensors', ()))

        self._latest = {name: None for name in SENSOR_NAMES}        # newest converted measurement
        self._received_at = {name: None for name in SENSOR_NAMES}   # node-clock time of arrival
        self._last_log = {}
        self._waiting_announced = False
        self._steps = 0
        self._shutting_down = False

        self.create_subscription(LaserScan, p('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, p('image_topic'), self._on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic'), self._on_odometry, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)

        try:
            self.impl.on_start()
        except Exception:
            self.get_logger().error(f'on_start() raised:\n{traceback.format_exc()}')
        self.timer = self.create_timer(self.control_period_s, self._tick)
        self.get_logger().info(
            f'running {type(self.impl).__name__} ({spec}) at {1.0 / self.control_period_s:.0f} Hz; '
            f'required sensors: {self.required or "none"}; publishing {p("cmd_vel_topic")}; Ctrl+C stops the rover')

    # -- inputs
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _store(self, name: str, convert, msg) -> None:
        if self._now_s() <= 0.0:
            return      # simulation clock not running yet (use_sim_time reads 0): an arrival time of 0 would look stale later
        try:
            self._latest[name] = convert(msg)
        except Exception as exc:
            self._log_every(f'convert_{name}', 5.0, 'warn', f'ignoring invalid {name} message: {exc}')
            return
        self._received_at[name] = self._now_s()

    def _on_scan(self, msg: LaserScan) -> None:
        self._store('lidar', lidar_scan_from_msg, msg)

    def _on_image(self, msg: Image) -> None:
        self._store('camera', camera_image_from_msg, msg)

    def _on_odometry(self, msg: Odometry) -> None:
        self._store('odometry', odometry_from_msg, msg)

    def snapshot(self, now_s: float) -> SensorData:
        age = {n: (None if self._received_at[n] is None else max(0.0, now_s - self._received_at[n])) for n in SENSOR_NAMES}
        return SensorData(
            time_s=now_s, lidar=self._latest['lidar'], camera=self._latest['camera'], odometry=self._latest['odometry'],
            lidar_age_s=age['lidar'], camera_age_s=age['camera'], odometry_age_s=age['odometry'])

    def sensor_problem(self, sensors: SensorData) -> Optional[str]:
        """Why ``step`` must not run now (a required sensor is missing or stale), or ``None``."""
        for name in self.required:
            age = getattr(sensors, f'{name}_age_s')
            if age is None:
                return f'waiting for {name} data'
            if age > self.sensor_timeout_s:
                return f'{name} data is stale ({age:.2f} s old, limit {self.sensor_timeout_s:.2f} s)'
        return None

    # -- control loop
    def _tick(self) -> None:
        if self._shutting_down:
            return
        now = self._now_s()
        if now <= 0.0:
            return      # no clock yet: nothing to decide, nothing published (the gate keeps the rover stopped)
        sensors = self.snapshot(now)

        problem = self.sensor_problem(sensors)
        if problem is not None:
            raw: object = STOP
            if problem.startswith('waiting'):
                if not self._waiting_announced:
                    self._waiting_announced = True
                    self.get_logger().info(f'{problem}; the rover stays stopped')
            else:
                self._log_every('sensors', 2.0, 'warn', f'{problem}: stopping the rover')
        else:
            try:
                raw = self.impl.step(sensors)
                self._steps += 1
            except Exception:
                raw = STOP
                self._log_every('step_error', 2.0, 'error', f'step() raised an exception, stopping the rover:\n{traceback.format_exc()}')

        command, issue = validate_command(raw)
        if issue is not None:
            self._log_every('command', 2.0, 'warn', issue)
        self.cmd_pub.publish(twist_from_command(command))

    def _log_every(self, key: str, period_s: float, level: str, message: str) -> None:
        wall = time.monotonic()
        if wall - self._last_log.get(key, -1e9) >= period_s:
            self._last_log[key] = wall
            # One call site per severity: rclpy forbids a single call site that logs with different severities.
            logger = self.get_logger()
            if level == 'error':
                logger.error(message)
            elif level == 'warn':
                logger.warning(message)
            else:
                logger.info(message)

    # -- shutdown
    def shutdown(self, repeats: int = 5) -> None:
        """Stop the implementation and command zero velocity; the drive controller brings the rover to rest smoothly."""
        self._shutting_down = True      # the control timer must not publish after the stop
        self.timer.cancel()
        try:
            self.impl.on_stop()
        except Exception:
            self.get_logger().error(f'on_stop() raised:\n{traceback.format_exc()}')
        for _ in range(repeats):        # a few copies: a single message could be lost to a subscriber that is just matching
            if not rclpy.ok():
                break
            self.cmd_pub.publish(twist_from_command(STOP))
            time.sleep(0.02)
        self.get_logger().info('autonomy runtime stopped; rover command is zero')


def main(args=None) -> int:
    # Handle SIGINT/SIGTERM ourselves: rclpy's default handler would shut the context down before we can publish the stop.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = []
    signal.signal(signal.SIGINT, lambda *_: stop_requested.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop_requested.append(True))
    try:
        node = AutonomyRuntime()
    except ImplementationError as exc:
        print(f'[autonomy_runtime] ERROR: {exc}', file=sys.stderr, flush=True)
        rclpy.shutdown()
        return 2
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
