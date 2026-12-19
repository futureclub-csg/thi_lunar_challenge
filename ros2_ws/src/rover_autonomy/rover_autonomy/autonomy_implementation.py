"""YOUR AUTONOMY IMPLEMENTATION - this is the file you edit.

The runtime (``autonomy_runtime.py``) calls ``AutonomyImplementation.step`` 20 times per second with the newest sensor data and
sends the ``MotionCommand`` you return to the rover. It handles ROS 2, message conversion, command limits and safety stops
for you. As delivered, the rover stays stationary.

Start:  ./scripts/run_autonomy.sh            (the file is used directly, no rebuild needed after saving)
Stop:   Ctrl+C in that terminal (the rover brakes smoothly and stops)

What you get in ``step(sensors)``              (full reference: docs/autonomy_interface.md)
    sensors.lidar     LidarScan   raw ranges_m + angles_rad; .valid marks usable rays; .nearest(a_min, a_max), .points_xy_m()
    sensors.camera    CameraImage RGB uint8 array .rgb with shape (240, 320, 3)
    sensors.odometry  Odometry2D  x, y, yaw (wheel odometry, drifts), linear and angular velocity
    sensors.beacon    BeaconSignal .bearing_rad = direction to the goal (0 = ahead, > 0 = left, None = no signal; Levels 1 and 2)
    sensors.target_reached  bool   Level 1 only: the rover is within the arrival radius of the target
    sensors.camera_calibration  CameraCalibration  focal lengths and principal point of the camera, in pixels
    sensors.time_s    robot clock in seconds (simulation time); *_age_s tells how old each measurement is
What you return                                 MotionCommand(linear_mps=..., angular_radps=...)
    linear_mps    forward speed in m/s (negative = backward), limit +-0.6
    angular_radps turn rate in rad/s, positive = counter-clockwise (left), limit +-1.2
    The rover's drive controller limits the speeds and ramps forward-speed changes (0.5 m/s^2): a stop from full speed takes about 1.2 s and 0.4 m.

The rover does NOT avoid obstacles by itself. Crater rims are raised ridges: driving into one can flip the rover.

You are free to structure your code as you like: helper functions, classes, extra modules, state machines, mapping,
planning, optimisation, learning-based methods. Only ``step`` and the class name are required by the runtime.
"""

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData, CameraImage
import cv2
import numpy as np
import math

REPORT_PERIOD = 1.0
MARKER_DICTIONARY = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)      # OpenCV 4.6 API (the version in the container image)

class AutonomyImplementation(AutonomyBase):
    # Sensors that must be fresh before step() runs; otherwise the rover is stopped. Add "camera", "odometry" or "beacon" if you use them.
    required_sensors = ('lidar','beacon','camera',)
    marker_visible = False
    marker_pos = 'left' # either left or right
    marker_was_visible_last_time = False # check if we saw the marker the last time step was run.
    loop_run = 0

    def on_start(self) -> None:
        """Called once before the first step. Create your state here."""
        self.next_report_time_s = 0.0

    def report(self, camera: CameraImage) -> None:
        grey_image = cv2.cvtColor(camera.rgb, cv2.COLOR_RGB2GRAY)          # the detector works on a grey image
        corners_of_markers, ids, _ = cv2.aruco.detectMarkers(grey_image, MARKER_DICTIONARY)
        if ids is None:
            self.log('markers: none visible')
            self.marker_visible = False
            return
        for marker_id, corners in zip(ids.ravel(), corners_of_markers):
            corner_pixels = corners.reshape(4, 2)                           # four (column, row) points, clockwise
            side_lengths_px = np.linalg.norm(corner_pixels - np.roll(corner_pixels, 1, axis=0), axis=1)
            centre_column_px = corner_pixels[:, 0].mean()
            self.log(f'marker {marker_id}: about {side_lengths_px.mean():.0f} pixels wide, centre at image column '
                     f'{centre_column_px:.0f} of {camera.width}')

            # return usable data
            left = camera.width/2 - 50
            right = camera.width/2 -50
            if centre_column_px < left:
                self.marker_pos = 'left'
            elif centre_column_px < right:
                self.marker_pos = 'right'
            elif centre_column_px > right and centre_column_px > left:
                self.marker_pos = 'center'
            else:
                self.marker_pos = 'not_visible'

    def arduino_map(self, x, in_min, in_max, out_min, out_max):
        self.log((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min)
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

    def step(self, sensors: SensorData) -> MotionCommand:
        """Called at 20 Hz. Return the motion command for the next 50 ms."""

        self.loop_run + 1
        loop_checker = 0
        radius = 20
        speed = 0.3
        goal_direction = 0
        target_reached = False
        # 1. SENSOR PROCESSING
        #    Turn raw measurements into the quantities you need (filtered ranges, sector minima, image features, ...).
        #    For example:  scan = sensors.lidar   (a LidarScan: never None here, because lidar is a required sensor)
        # TODO

        # 2. OBSTACLE DETECTION
        #    Decide where obstacles are relative to the rover (distance and bearing; craters rims are above the scan plane).
        # TODO

        # 3. DECISION MAKING
        #    Choose what to do: keep going, turn, stop, follow a target, ... (a state machine is a good start).
        # TODO

        # 4. MOTION PLANNING / CONTROL
        #    Convert the decision into desired speeds (for example proportional control on a bearing error).
        # TODO

        # 5. MOTION COMMAND GENERATION
        #    Return the command. Out-of-range values are limited and speed changes are ramped by the rover's drive controller.
        #return STOP
    
        ahead = sensors.lidar.nearest(-math.radians(radius), math.radians(radius))      # (range in m, bearing in rad) of the closest return ahead, or None

        if sensors.time_s >= self.next_report_time_s:
            # beacon direction
            self.next_report_time_s = sensors.time_s + REPORT_PERIOD
            bearing_rad = sensors.beacon.bearing_rad          # a number in radians, or None
            goal_direction = self.arduino_map(bearing_rad, -360, 360, -1.2, 1.2)
            target_reached = sensors.target_reached
            if bearing_rad is None:
                direction_text = 'no direction (the beacon is switched off here)'
            else:
                side = 'left' if bearing_rad > 0 else 'right'
                direction_text = f'{math.degrees(bearing_rad):+.0f} degrees ({side} of the nose)'
            # target_reached is only ever True in Level 1: it means "you are close to the target".
            self.log(f'beacon: {direction_text} | close to the target: {sensors.target_reached}')

            # ArUco near?
            self.report(sensors.camera)

            # first run?
            if self.loop_run == 1:
                return MotionCommand(linear_mps=0, angular_radps=goal_direction)

        if ahead is not None and ahead[0] <= 1.2 and target_reached == False:
            if loop_checker == 0:
                loop_checker += 1
                return MotionCommand(linear_mps=0, angular_radps=20)
            elif loop_checker == 1:
                ahead = sensors.lidar.nearest(-math.radians(20), math.radians(20))
                if ahead is not None and ahead[0] < 1.2:
                    # if nothing is in the way drive forward
                    return MotionCommand(linear_mps=speed, angular_radps=goal_direction)
                else:
                    loop_checker = 0
        elif target_reached == True and self.marker_visible == True:
            self.marker_was_visible_last_time = True
            if self.marker_pos == 'left':
                return MotionCommand(linear_mps=speed, angular_radps=-20)
            elif self.marker_pos == 'right':
                return MotionCommand(linear_mps=speed, angular_radps=20)
            elif self.marker_pos == 'center':
                return MotionCommand(linear_mps=speed, angular_radps=0)
        elif target_reached and self.marker_visible == False:
            # turn around when near but not visible
            return MotionCommand(linear_mps=0, angular_radps=10)
        # if nothing is in the way drive forward
        return MotionCommand(linear_mps=speed, angular_radps=goal_direction)
    