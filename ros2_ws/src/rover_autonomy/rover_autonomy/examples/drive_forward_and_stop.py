"""Example 3 - sending motion commands. Drives straight ahead for 3 seconds at 0.2 m/s (about 0.5 - 0.6 m: the rover needs 0.4 s to speed up),
then stops. It uses time only: it does not look at any sensor and does not avoid anything, so start it in open space.

What it shows: what a MotionCommand is, how to do something for a while using the clock, and that the rover needs time to speed up and
to stop (the drive controller limits forward acceleration to 0.5 m/s^2).

Run:  ./scripts/run_autonomy.sh --example drive_forward_and_stop
"""

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

DRIVE_SPEED_MPS = 0.2                            # forward speed in metres per second
DRIVE_DURATION_S = 3.0                           # how long to command it, in seconds


class DriveForwardAndStop(AutonomyBase):
    required_sensors = ()                        # no sensor is needed: step() runs as soon as the runtime has a clock

    def on_start(self) -> None:
        self.start_time_s = None
        self.finished = False

    def step(self, sensors: SensorData) -> MotionCommand:
        # sensors.time_s is the robot clock in seconds (simulation time). Remember when the first step happened.
        if self.start_time_s is None:
            self.start_time_s = sensors.time_s
        elapsed_s = sensors.time_s - self.start_time_s

        if elapsed_s < DRIVE_DURATION_S:
            # linear_mps: forward speed (negative = backwards); angular_radps: turn rate (positive = turn left).
            return MotionCommand(linear_mps=DRIVE_SPEED_MPS, angular_radps=0.0)

        if not self.finished:
            self.finished = True
            self.log('done: commanding zero speed (the rover brakes smoothly, it needs about 0.4 s to stop from 0.2 m/s)')
        return STOP                              # STOP is MotionCommand(0.0, 0.0)
