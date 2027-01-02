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

MARKER_DICTIONARY = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)      # OpenCV 4.6 API (the version in the container image)
DEBUG = True
DEBUG_LEVEL = 2 # 1 logs basic debug stuff; 2 is more intense and 3 logs everything
DEFAULT_SPEED = 0.6
FRONT_HALF_ANGLE_RAD = math.radians(15.0)       # "straight ahead" = within 15 degrees to the left or right of the nose


class AutonomyImplementation(AutonomyBase):
    # Sensors that must be fresh before step() runs; otherwise the rover is stopped. Add "camera", "odometry" or "beacon" if you use them.
    required_sensors = ('lidar','beacon','camera',)
    loop_run = 0

    def beacon_report(self, sensors: SensorData):
        bearing_rad = sensors.beacon.bearing_rad if sensors.beacon is not None else None
        if bearing_rad is None:
            direction_text = 'no direction (the beacon is switched off here)'
        else:
            side = 'left' if bearing_rad > 0 else 'right'
            direction_text = f'{math.degrees(bearing_rad):+.0f} degrees ({side} of the nose)'
        # target_reached is only ever True in Level 1: it means "you are close to the target".

        # if debug: log into cmd
        if DEBUG == True and DEBUG_LEVEL >= 2:
            self.log(f'beacon: {direction_text} | close to the target: {sensors.target_reached}')
        return [bearing_rad, sensors.target_reached]

    def camera_report(self, camera: CameraImage):
        grey_image = cv2.cvtColor(camera.rgb, cv2.COLOR_RGB2GRAY)          # the detector works on a grey image
        corners_of_markers, ids, _ = cv2.aruco.detectMarkers(grey_image, MARKER_DICTIONARY)
        if ids is None:
            self.log('markers: none visible')
            return
        for marker_id, corners in zip(ids.ravel(), corners_of_markers):
            corner_pixels = corners.reshape(4, 2)                           # four (column, row) points, clockwise
            side_lengths_px = np.linalg.norm(corner_pixels - np.roll(corner_pixels, 1, axis=0), axis=1)
            centre_column_px = corner_pixels[:, 0].mean()

            if DEBUG == True and DEBUG_LEVEL >= 2:
                self.log(f'marker {marker_id}: about {side_lengths_px.mean():.0f} pixels wide, centre at image column '
                        f'{centre_column_px:.0f} of {camera.width}')

        return [marker_id, centre_column_px, camera.width]

    def on_start(self) -> None:
        """Called once before the first step. Create your state here."""
        self.loop_run = 0
            
    def step(self, sensors: SensorData) -> MotionCommand:
        """Called at 20 Hz. Return the motion command for the next 50 ms."""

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

        """
        TURN TO BEACON STUFF
        """
        bearing_rad = self.beacon_report(sensors)
        beacon_ahead = False
        if DEBUG == True and DEBUG_LEVEL == 3:
            self.log(bearing_rad)
    
        if abs(math.degrees(bearing_rad[0])) > 5:
            if bearing_rad[0] is None or abs(bearing_rad[0]) <= math.radians(5.0):
                return STOP

            # Turn in place toward the beacon. This rate is above the rover's turn-in-place dead zone.
            beacon_ahead = False
            angular_radps = math.copysign(0.8, bearing_rad[0])
            return MotionCommand(linear_mps=0.0, angular_radps=angular_radps)
        
        elif DEBUG == True:
            self.log("turned to beacon finished")

        else:
            # if finished of course, the beacon is ahead
            beacon_ahead = True

        """
        CAMERA STUFF
        """
        camera_report = self.camera_report(sensors.camera)
        if DEBUG == True and DEBUG_LEVEL >= 2:
            self.log(camera_report)

        #  camera_report[0] != None means SOME marker got detected
        if camera_report[0] != None and beacon_ahead == True:
            # cngrlt! you've reached the beacon!
            if bearing_rad[1] == False:
                return MotionCommand(linear_mps=DEFAULT_SPEED, angular_radps=0)
            else:
                return STOP
        elif beacon_ahead == True and camera_report[0] == None:
            # there needs to be an obstacle...
            """
            LIDAR STUFF
            """
            lidar = sensors.lidar
            angles_rad, ranges_m = lidar.valid_points()
            if len(ranges_m) == 0 and DEBUG == True:
                self.log('LiDAR: no valid returns: nothing within range')
                return
        
            # nearest(min_angle, max_angle) returns (range in m, bearing in rad) of the closest return in that sector, or None.
            closest = lidar.nearest(-math.pi / 2, math.pi / 2)                  # the whole field of view
            ahead = lidar.nearest(-FRONT_HALF_ANGLE_RAD, FRONT_HALF_ANGLE_RAD)

            if ahead is not None and ahead[0] < 1.2:
                # TODO
                self.log("TODO; drive around obstacle")
            else:
                return MotionCommand(linear_mps=DEFAULT_SPEED, angular_radps=0)

        if DEBUG == True:
            self.log("GNGRL  end of file")