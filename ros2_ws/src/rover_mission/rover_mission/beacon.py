"""Directional beacon model: what the rover is told about the direction to the goal. Plain Python, no ROS dependency.

The beacon runs on the trusted side (it needs the rover's true pose) but publishes only what a real direction sensor would
deliver: the bearing in the rover frame. Never absolute coordinates, never the distance.

Bearing convention (ROS, REP 103: 0 = ahead, positive = left): see geometry.py.
"""

from __future__ import annotations

import random
from typing import Optional

from rover_mission.geometry import distance_m, relative_bearing_rad, wrap_angle
from rover_mission.mission_definition import BEACON_NONE, BEACON_UNTIL_REGION, BeaconSpec, Target


class Beacon:
    """Bearing source for one mission. ``bearing`` returns ``None`` while the signal is intentionally unavailable."""

    def __init__(self, spec: BeaconSpec, goal: Optional[Target]) -> None:
        self._spec = spec
        self._goal = goal
        self._rng = random.Random(spec.seed)
        self._lost_in_region = False

    def reset(self) -> None:
        self._rng = random.Random(self._spec.seed)
        self._lost_in_region = False

    def bearing(self, x_m: float, y_m: float, yaw_rad: float) -> Optional[float]:
        if self._spec.mode == BEACON_NONE or self._goal is None:
            return None
        if self._spec.mode == BEACON_UNTIL_REGION:
            # Latched: once the rover has entered the target region the signal stays off, so it cannot flicker at the boundary
            # while the rover drives along it, and the rover is never told twice that it has arrived somewhere.
            self._lost_in_region |= distance_m(x_m, y_m, self._goal) <= self._spec.cutoff_radius_m
            if self._lost_in_region:
                return None
        noise = self._rng.gauss(0.0, self._spec.bearing_noise_std_rad) if self._spec.bearing_noise_std_rad > 0.0 else 0.0
        return wrap_angle(relative_bearing_rad(x_m, y_m, yaw_rad, self._goal) + noise)
