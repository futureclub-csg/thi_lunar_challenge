"""Example 1 - reading the LiDAR. Prints a short report once per second; the rover stays stopped.

What it shows: how to get the LiDAR scan, which rays are usable, and how to ask "what is the closest thing in front of me?".

Run:  ./scripts/run_autonomy.sh --example lidar_report
"""

import math

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

REPORT_PERIOD_S = 1.0                           # seconds between two reports
FRONT_HALF_ANGLE_RAD = math.radians(15.0)       # "straight ahead" = within 15 degrees to the left or right of the nose


class LidarReport(AutonomyBase):
    # step() is only called while a fresh LiDAR scan is available; otherwise the runtime stops the rover and waits.
    required_sensors = ('lidar',)

    def on_start(self) -> None:
        self.next_report_time_s = 0.0

    def step(self, sensors: SensorData) -> MotionCommand:
        if sensors.time_s >= self.next_report_time_s:
            self.next_report_time_s = sensors.time_s + REPORT_PERIOD_S
            self.report(sensors)
        return STOP                              # this example never drives

    def report(self, sensors: SensorData) -> None:
        scan = sensors.lidar

        # A scan has one range per ray. Rays that hit nothing within 8 m (or are invalid) must not be used: valid_points()
        # returns only the usable ones, as two arrays: the bearing of every ray in radians and its range in metres.
        angles_rad, ranges_m = scan.valid_points()
        if len(ranges_m) == 0:
            self.log('LiDAR: no valid returns: nothing within range')
            return

        # nearest(min_angle, max_angle) returns (range in m, bearing in rad) of the closest return in that sector, or None.
        closest = scan.nearest(-math.pi / 2, math.pi / 2)                  # the whole field of view
        ahead = scan.nearest(-FRONT_HALF_ANGLE_RAD, FRONT_HALF_ANGLE_RAD)

        closest_text = f'{closest[0]:.2f} m at {math.degrees(closest[1]):+.0f} deg'      # positive angle = to the left
        ahead_text = 'clear' if ahead is None else f'{ahead[0]:.2f} m'
        self.log(f'LiDAR: {len(ranges_m)} of {len(scan.ranges_m)} rays valid | closest: {closest_text} | straight ahead: {ahead_text} '
                 f'| scan is {sensors.lidar_age_s:.2f} s old')
