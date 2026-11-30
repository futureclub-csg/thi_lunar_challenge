"""Example 7 - finding ArUco markers in the camera image with OpenCV. Prints which markers it sees, once per second; the rover stays stopped.

What it shows: classical image processing without any neural network. Every science station carries an ArUco marker (dictionary
4x4_50, ids 11 to 14) on all four sides. OpenCV returns the four corners of every marker it recognises; from them you get the marker's
id, its size in pixels (the bigger, the closer) and where it is in the picture (left or right of the centre, which is a direction).

Run:  ./scripts/run_autonomy.sh --example marker_report
"""

import cv2
import numpy as np

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, CameraImage, MotionCommand, SensorData

REPORT_PERIOD_S = 1.0
MARKER_DICTIONARY = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)      # OpenCV 4.6 API (the version in the container image)


class MarkerReport(AutonomyBase):
    required_sensors = ('camera',)

    def on_start(self) -> None:
        self.next_report_time_s = 0.0

    def step(self, sensors: SensorData) -> MotionCommand:
        if sensors.time_s >= self.next_report_time_s:
            self.next_report_time_s = sensors.time_s + REPORT_PERIOD_S
            self.report(sensors.camera)
        return STOP

    def report(self, camera: CameraImage) -> None:
        grey_image = cv2.cvtColor(camera.rgb, cv2.COLOR_RGB2GRAY)          # the detector works on a grey image
        corners_of_markers, ids, _ = cv2.aruco.detectMarkers(grey_image, MARKER_DICTIONARY)
        if ids is None:
            self.log('markers: none visible')
            return
        for marker_id, corners in zip(ids.ravel(), corners_of_markers):
            corner_pixels = corners.reshape(4, 2)                           # four (column, row) points, clockwise
            side_lengths_px = np.linalg.norm(corner_pixels - np.roll(corner_pixels, 1, axis=0), axis=1)
            centre_column_px = corner_pixels[:, 0].mean()
            self.log(f'marker {marker_id}: about {side_lengths_px.mean():.0f} pixels wide, centre at image column '
                     f'{centre_column_px:.0f} of {camera.width}')
