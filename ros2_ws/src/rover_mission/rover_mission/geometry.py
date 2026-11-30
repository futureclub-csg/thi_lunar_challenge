"""Planar geometry shared by the beacon, the evaluator and the mission node. Plain Python, no ROS dependency.

Convention (ROS, REP 103): bearings are measured from the rover's forward axis, counter-clockwise:
    0 = target straight ahead,   > 0 = target to the left,   < 0 = target to the right,   +-pi = target behind.
"""

import math

from rover_mission.mission_definition import Target


def wrap_angle(angle_rad: float) -> float:
    """Wrap to [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def distance_m(x_m: float, y_m: float, target: Target) -> float:
    return math.hypot(target.x_m - x_m, target.y_m - y_m)


def relative_bearing_rad(x_m: float, y_m: float, yaw_rad: float, target: Target) -> float:
    """Direction to ``target`` in the rover frame (see module docstring)."""
    return wrap_angle(math.atan2(target.y_m - y_m, target.x_m - x_m) - yaw_rad)
