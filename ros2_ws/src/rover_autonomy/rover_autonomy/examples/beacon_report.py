"""Example 6 - reading the beacon. Prints the direction to the target once per second; the rover stays stopped.

What it shows: the beacon tells you the direction to the target, measured from the rover's nose: 0 = straight ahead, positive = to the left,
negative = to the right. It tells you nothing about the distance. Sometimes the beacon is deliberately off (Level 2 close to the target,
Level 3): then there is no direction, and your code has to cope.

Needs a mission with a beacon:  ./scripts/run_training_simulation.sh --mission 1
Run:  ./scripts/run_autonomy.sh --example beacon_report
"""

import math

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

REPORT_PERIOD_S = 1.0


class BeaconReport(AutonomyBase):
    # "beacon" here means: step() waits until the beacon delivers messages. A beacon that delivers messages without a
    # direction (bearing_rad is None) still counts as present, so step() keeps running in that case.
    required_sensors = ('beacon',)

    def on_start(self) -> None:
        self.next_report_time_s = 0.0

    def step(self, sensors: SensorData) -> MotionCommand:
        if sensors.time_s >= self.next_report_time_s:
            self.next_report_time_s = sensors.time_s + REPORT_PERIOD_S
            bearing_rad = sensors.beacon.bearing_rad          # a number in radians, or None
            if bearing_rad is None:
                direction_text = 'no direction (the beacon is switched off here)'
            else:
                side = 'left' if bearing_rad > 0 else 'right'
                direction_text = f'{math.degrees(bearing_rad):+.0f} degrees ({side} of the nose)'
            # target_reached is only ever True in Level 1: it means "you are close to the target".
            self.log(f'beacon: {direction_text} | close to the target: {sensors.target_reached}')
        return STOP
