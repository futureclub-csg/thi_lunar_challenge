"""Example 3 - generating motion commands. Drives about 0.4 m forward, pauses, turns about 45 degrees left, and stops.
It uses time only: it does NOT look at the LiDAR and does not avoid anything. Start it in open space.

Run:  ./scripts/run_autonomy.sh --example drive_forward_and_stop
"""

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

# (duration in seconds, command) - the rover's drive controller ramps the velocity changes between segments
PROGRAM = (
    (2.0, MotionCommand(linear_mps=0.2)),       # forward at 0.2 m/s
    (1.5, STOP),
    (1.5, MotionCommand(angular_radps=0.5)),    # turn left at 0.5 rad/s
    (1.5, STOP),
)


class DriveForwardAndStop(AutonomyBase):
    required_sensors = ()                       # needs no sensor

    def on_start(self) -> None:
        self._t0 = None

    def step(self, sensors: SensorData) -> MotionCommand:
        if self._t0 is None:
            self._t0 = sensors.time_s
        elapsed = sensors.time_s - self._t0
        for duration, command in PROGRAM:
            if elapsed < duration:
                return command
            elapsed -= duration
        return STOP
