"""Autonomy interface: the contract between an autonomy implementation and the rover.

This module is plain Python (numpy only). It has no ROS dependency, so an implementation can be developed and
unit-tested without a simulator (see ``test/``). The ROS 2 side is ``autonomy_runtime.py``.

    Autonomy implementation  (your code: subclass of AutonomyBase)
              |   SensorData  ->  MotionCommand      <- this module
    Autonomy runtime         (ROS 2 node: subscriptions, conversion, control loop, safety)
              |   /scan  /front_camera/image_raw  /odom  /beacon/direction  /target/arrived   |   /cmd_vel
    ROS 2 runtime / motion command gate / Gazebo or physical rover

Conventions (all SI units)
    Frames        x forward, y left, z up. Angles are counter-clockwise (positive = to the left), in radians.
    Time          seconds on the robot clock (simulation time in Gazebo; the clock stops when the simulation is paused).
    Raw data      sensor arrays are passed on unmodified. Invalid measurements are *marked* (see ``LidarScan.valid``), never removed.
    Missing data  a sensor that has never delivered data is ``None``; ``*_age_s`` tells how old the newest measurement is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cached_property
from typing import Optional, Tuple

import numpy as np


# --- rover limits ------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class RoverLimits:
    """Motion limits of the rover, as information for implementations (planning, stopping distances).

    The values mirror ``rover_gazebo/config/rover_controllers.yaml`` (a test keeps them in sync). **They are enforced by the
    rover's drive controller, for every command source** (this framework, manual control or a node publishing ``/cmd_vel``
    directly): speed and turn-rate limits clamp the command, and forward-speed changes are limited to
    ``max_linear_accel_mps2`` because the light rover tilts by several degrees on abrupt changes and flips on a step to full
    speed (lunar gravity). Measured stopping distance from 0.6 m/s: 0.38 m (``v**2 / (2 * a)``) after 1.2 s. The turn rate is
    not ramped: steps up to 1.2 rad/s, also while driving at 0.6 m/s, tilt the rover by < 0.2 deg.
    """
    max_linear_mps: float = 0.6
    max_angular_radps: float = 1.2
    max_linear_accel_mps2: float = 0.5


ROVER_LIMITS = RoverLimits()


# --- measurements --------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class LidarScan:
    """One planar LiDAR sweep (ROS ``sensor_msgs/LaserScan``), frame ``lidar_link``.

    Simulated sensor: 181 rays, -90 deg ... +90 deg (1 deg steps), range 0.1 ... 8.0 m, 10 Hz, one horizontal plane about
    0.19 m above level ground, mounted at the front. Angle 0 is straight ahead, positive angles are to the left.
    ``ranges_m`` is the raw array: ``inf`` means "no return within range", ``nan`` an invalid measurement. Use ``valid``.
    """
    stamp_s: float
    frame_id: str
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float
    ranges_m: np.ndarray

    @cached_property
    def angles_rad(self) -> np.ndarray:
        """Bearing of every ray (same length as ``ranges_m``)."""
        return self.angle_min_rad + self.angle_increment_rad * np.arange(len(self.ranges_m))

    @cached_property
    def valid(self) -> np.ndarray:
        """Boolean mask of usable measurements: finite and within [range_min, range_max]."""
        r = self.ranges_m
        with np.errstate(invalid="ignore"):
            return np.isfinite(r) & (r >= self.range_min_m) & (r <= self.range_max_m)

    def valid_points(self) -> Tuple[np.ndarray, np.ndarray]:
        """``(angles_rad, ranges_m)`` of the valid measurements only."""
        m = self.valid
        return self.angles_rad[m], self.ranges_m[m]

    def points_xy_m(self) -> np.ndarray:
        """Valid returns as an (N, 2) array of ``[x, y]`` in the LiDAR frame (x forward, y left), metres."""
        a, r = self.valid_points()
        return np.column_stack((r * np.cos(a), r * np.sin(a)))

    def nearest(self, min_angle_rad: float, max_angle_rad: float) -> Optional[Tuple[float, float]]:
        """Closest valid return with bearing in [min_angle, max_angle]: ``(range_m, angle_rad)`` or ``None`` if there is none."""
        a, r = self.valid_points()
        m = (a >= min_angle_rad) & (a <= max_angle_rad)
        if not m.any():
            return None
        i = int(np.argmin(r[m]))
        return float(r[m][i]), float(a[m][i])


@dataclass(frozen=True)
class CameraImage:
    """One image of the front camera, ``rgb`` is a uint8 array of shape (height, width, 3) in RGB order.

    Simulated sensor: 320 x 240 pixels, 8 Hz, horizontal field of view 60 deg (1.047 rad), mounted on the front face of
    the body, slightly tilted down. Row 0 is the top of the image.
    """
    stamp_s: float
    frame_id: str
    rgb: np.ndarray

    @property
    def height(self) -> int:
        return int(self.rgb.shape[0])

    @property
    def width(self) -> int:
        return int(self.rgb.shape[1])


@dataclass(frozen=True)
class Odometry2D:
    """Wheel odometry in the ``odom`` frame (origin and heading = rover pose at start). Not ground truth: it drifts,
    in particular when wheels slip. ``yaw_rad`` is counter-clockwise, 0 = initial heading."""
    stamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    linear_mps: float
    angular_radps: float


@dataclass(frozen=True)
class BeaconSignal:
    """Directional beacon: where the goal is, relative to the rover (no distance, no coordinates).

    ``bearing_rad`` is measured from the rover's forward axis, counter-clockwise: 0 = straight ahead, positive = to the left,
    negative = to the right, +-pi = behind. ``None`` means the beacon is *intentionally* not providing a direction (for example
    inside the target region in Level 2, or in Level 3); the beacon itself is working. A beacon that stops delivering messages
    shows up as a growing ``SensorData.beacon_age_s`` instead.
    """
    stamp_s: float
    bearing_rad: Optional[float]

    @property
    def available(self) -> bool:
        return self.bearing_rad is not None


@dataclass(frozen=True)
class CameraCalibration:
    """Pinhole model of the front camera (ROS ``sensor_msgs/CameraInfo``): focal lengths and principal point in pixels."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: Tuple[float, ...] = ()

    @property
    def matrix(self) -> np.ndarray:
        """Camera matrix K (3 x 3), as used by OpenCV."""
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class SensorData:
    """Everything an implementation may use in one control step.

    ``None`` = never received. ``*_age_s`` = seconds since the newest measurement arrived (``None`` if never). The runtime
    already stops the rover when a sensor listed in ``AutonomyBase.required_sensors`` is missing or stale (older than the
    runtime's ``sensor_timeout_s``, 0.5 s), so ``step`` is only called with fresh data for those.
    """
    time_s: float
    lidar: Optional[LidarScan] = None
    camera: Optional[CameraImage] = None
    odometry: Optional[Odometry2D] = None
    lidar_age_s: Optional[float] = None
    camera_age_s: Optional[float] = None
    odometry_age_s: Optional[float] = None
    beacon: Optional[BeaconSignal] = None
    beacon_age_s: Optional[float] = None
    camera_calibration: Optional[CameraCalibration] = None    # constant; not subject to ``required_sensors``
    target_reached: bool = False        # Level 1 only: the rover is within the arrival radius of the target (always False otherwise)


SENSOR_NAMES = ("lidar", "camera", "odometry", "beacon")


# --- commands ---------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class MotionCommand:
    """Requested body velocity: ``linear_mps`` forward (negative = backward), ``angular_radps`` counter-clockwise (left turn)."""
    linear_mps: float = 0.0
    angular_radps: float = 0.0


STOP = MotionCommand()


def validate_command(command: object, limits: RoverLimits = ROVER_LIMITS) -> Tuple[MotionCommand, Optional[str]]:
    """Check what an implementation returned; return ``(command to send, issue or None)``.

    * not a ``MotionCommand`` or containing a non-finite value -> ``STOP`` (reported as an issue)
    * beyond the rover limits -> sent unchanged and reported: clamping is done once, by the rover's drive controller
      (see ``RoverLimits``), so that no command source can bypass it and the limits are defined in one place only.

    No obstacle avoidance and no goal logic: collision avoidance is the implementation's task.
    """
    if not isinstance(command, MotionCommand):
        return STOP, f"step() must return a MotionCommand, got {type(command).__name__}: stopping"
    if not (math.isfinite(command.linear_mps) and math.isfinite(command.angular_radps)):
        return STOP, f"non-finite command {command}: stopping"
    if abs(command.linear_mps) > limits.max_linear_mps or abs(command.angular_radps) > limits.max_angular_radps:
        return command, (f"command {command.linear_mps:.2f} m/s, {command.angular_radps:.2f} rad/s exceeds the rover limits "
                         f"({limits.max_linear_mps} m/s, {limits.max_angular_radps} rad/s): the drive controller limits it")
    return command, None


# --- base class of every autonomy implementation -----------------------------------------------------------------
class AutonomyBase:
    """Base class of an autonomy implementation.

    Subclass it, override ``step`` (and optionally ``on_start`` / ``on_stop``), and the runtime does the rest:

    ``required_sensors``  names (``"lidar"``, ``"camera"``, ``"odometry"``, ``"beacon"``) that must be fresh for ``step`` to
                          run. While one is missing or stale the rover is stopped and ``step`` is not called. Default: LiDAR
                          only. A beacon without a direction (``bearing_rad is None``) is *fresh*: only a silent beacon blocks.
    ``on_start()``        called once before the first ``step``.
    ``step(sensors)``     called at the runtime's control rate (default 20 Hz); returns a ``MotionCommand``.
    ``on_stop()``         called once at shutdown (the rover is stopped afterwards by the runtime).
    ``log(message)``      write a line to the log (printed with the ROS logger by the runtime).

    Your own state (counters, previous scans, a map, a state machine, a model...) lives in attributes of the subclass.
    """

    required_sensors: Tuple[str, ...] = ("lidar",)

    def log(self, message: str) -> None:  # replaced by the runtime
        print(message, flush=True)

    def on_start(self) -> None:
        pass

    def step(self, sensors: SensorData) -> MotionCommand:
        return STOP

    def on_stop(self) -> None:
        pass
