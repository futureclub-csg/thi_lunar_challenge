"""Example 2 - reading the front camera. Prints the image size and average colour once per second and saves one picture
to /tmp/front_camera.png; the rover stays stopped.

What it shows: the camera image is a numpy array (rows, columns, 3 colour channels). Everything you can do with such an array,
for example colour thresholds or OpenCV functions, you can do on the rover's picture.

Run:  ./scripts/run_autonomy.sh --example camera_report
"""

import cv2

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData

REPORT_PERIOD_S = 1.0
PICTURE_FILE = '/tmp/front_camera.png'


class CameraReport(AutonomyBase):
    required_sensors = ('camera',)               # this example does not need the LiDAR

    def on_start(self) -> None:
        self.next_report_time_s = 0.0
        self.picture_saved = False

    def step(self, sensors: SensorData) -> MotionCommand:
        image = sensors.camera

        if sensors.time_s >= self.next_report_time_s:
            self.next_report_time_s = sensors.time_s + REPORT_PERIOD_S
            # image.rgb has shape (height, width, 3): row 0 is the top of the picture, the channels are red, green, blue.
            # Averaging over the first two axes gives one mean value per colour channel (0 = black ... 255 = full intensity).
            red, green, blue = image.rgb.mean(axis=(0, 1))
            self.log(f'camera: {image.width} x {image.height} pixels, mean colour (R, G, B) = ({red:.0f}, {green:.0f}, {blue:.0f}), '
                     f'picture is {sensors.camera_age_s:.2f} s old')

        if not self.picture_saved:
            # OpenCV is part of the container image; it expects blue, green, red: reverse the channels.
            cv2.imwrite(PICTURE_FILE, image.rgb[:, :, ::-1])
            self.picture_saved = True
            self.log(f'saved {PICTURE_FILE}')
        return STOP
