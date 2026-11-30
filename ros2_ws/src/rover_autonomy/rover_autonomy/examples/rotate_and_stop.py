"""Example 5 - turning by a given angle with the odometry. Turns the rover 90 degrees to the left, then stops.

What it shows: how to use the wheel odometry (the heading `yaw_rad`) to close a loop: command a motion, measure the result, stop when the
goal is reached. It also shows how to handle angles correctly (they wrap around at +-180 degrees).
A fact about this rover: turning in place has a dead zone. Turn-rate commands below about 0.6 rad/s hardly move the rover, so the example turns at
0.8 rad/s. Odometry drifts, so it is good for angles over seconds, not for positions over minutes.

Run:  ./scripts/run_autonomy.sh --example rotate_and_stop
"""

import math

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

TARGET_TURN_RAD = math.radians(90.0)             # how far to turn, counter-clockwise (positive = left)
TURN_RATE_RADPS = 0.8                            # turn rate while turning (the dead zone is below about 0.6 rad/s)


class RotateAndStop(AutonomyBase):
    required_sensors = ('odometry',)             # the heading comes from the wheel odometry

    def on_start(self) -> None:
        self.start_yaw_rad = None
        self.finished = False

    def step(self, sensors: SensorData) -> MotionCommand:
        yaw_rad = sensors.odometry.yaw_rad       # heading in the odometry frame, counter-clockwise, in radians

        if self.start_yaw_rad is None:
            self.start_yaw_rad = yaw_rad         # remember the heading at the beginning

        # How far have we turned? Subtracting two angles can give 350 degrees instead of -10: math.remainder wraps the difference
        # into the range -180 ... +180 degrees.
        turned_rad = math.remainder(yaw_rad - self.start_yaw_rad, 2.0 * math.pi)

        if turned_rad < TARGET_TURN_RAD:
            return MotionCommand(linear_mps=0.0, angular_radps=TURN_RATE_RADPS)

        if not self.finished:
            self.finished = True
            self.log(f'done: turned {math.degrees(turned_rad):.0f} degrees')
        return STOP
