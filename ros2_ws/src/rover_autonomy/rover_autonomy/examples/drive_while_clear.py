"""Example 4 - the simplest sensor-driven behaviour: drive forward while the way ahead is clear, stop when it is not.

What it shows: reading the LiDAR inside step(), turning a measurement into a decision, and returning a different MotionCommand for
each case. It never steers: it only stops in front of an obstacle (and drives on again if the obstacle goes away). It is the smallest
useful body for the file you edit (``autonomy_implementation.py``).

Run:  ./scripts/run_autonomy.sh --example drive_while_clear
"""

import math

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

CRUISE_SPEED_MPS = 0.3                           # forward speed while the way is clear
# Stop when something is closer than this. Braking from 0.3 m/s takes about 0.1 m; the rest is margin, because the LiDAR sees a
# crater rim only at its crest, not on its slope.
STOP_DISTANCE_M = 1.2
PATH_HALF_ANGLE_RAD = math.radians(20.0)         # the way ahead = rays within 20 degrees left or right of the nose (the rover is ~0.5 m wide)


class DriveWhileClear(AutonomyBase):
    required_sensors = ('lidar',)                # without a fresh scan the runtime stops the rover by itself

    def step(self, sensors: SensorData) -> MotionCommand:
        # nearest(min_angle, max_angle) -> (range in m, bearing in rad) of the closest return in that sector, or None if nothing is there.
        obstacle = sensors.lidar.nearest(-PATH_HALF_ANGLE_RAD, PATH_HALF_ANGLE_RAD)

        if obstacle is not None and obstacle[0] < STOP_DISTANCE_M:
            return STOP                          # STOP is MotionCommand(0.0, 0.0)
        return MotionCommand(linear_mps=CRUISE_SPEED_MPS, angular_radps=0.0)     # angular_radps > 0 would turn left
