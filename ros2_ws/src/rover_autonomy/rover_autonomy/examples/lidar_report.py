"""Example 1 - reading the LiDAR. Prints a summary once per second; the rover stays stopped.

Run:  ./scripts/run_autonomy.sh --example lidar_report
"""

import math

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData


class LidarReport(AutonomyBase):
    required_sensors = ("lidar",)

    def on_start(self) -> None:
        self._next_report_s = 0.0

    def step(self, sensors: SensorData) -> MotionCommand:
        scan = sensors.lidar
        if sensors.time_s >= self._next_report_s:
            self._next_report_s = sensors.time_s + 1.0
            angles, ranges = scan.valid_points()                       # only usable rays
            front = scan.nearest(math.radians(-15), math.radians(15))  # (range_m, angle_rad) or None
            nearest = scan.nearest(-math.pi / 2, math.pi / 2)
            self.log(
                f'LiDAR: {len(scan.ranges_m)} rays, {len(ranges)} valid, '
                f'angles {math.degrees(scan.angle_min_rad):.0f}..{math.degrees(angles[-1] if len(angles) else 0):.0f} deg, '
                f'age {sensors.lidar_age_s:.2f} s | '
                f'closest: {"none" if nearest is None else f"{nearest[0]:.2f} m at {math.degrees(nearest[1]):+.0f} deg"} | '
                f'straight ahead (+-15 deg): {"clear" if front is None else f"{front[0]:.2f} m"}')
        return STOP
