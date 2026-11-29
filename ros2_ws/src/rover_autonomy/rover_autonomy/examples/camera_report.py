"""Example 2 - reading the front camera. Prints the image size and mean colour once per second and saves one picture to
/tmp/front_camera.png; the rover stays stopped.

Run:  ./scripts/run_autonomy.sh --example camera_report
"""

from rover_autonomy.autonomy_interface import STOP, AutonomyBase, MotionCommand, SensorData


class CameraReport(AutonomyBase):
    required_sensors = ("camera",)              # this example does not need the LiDAR

    def on_start(self) -> None:
        self._next_report_s = 0.0
        self._saved = False

    def step(self, sensors: SensorData) -> MotionCommand:
        image = sensors.camera
        if sensors.time_s >= self._next_report_s:
            self._next_report_s = sensors.time_s + 1.0
            red, green, blue = image.rgb.reshape(-1, 3).mean(axis=0)   # image.rgb is a (height, width, 3) uint8 array
            self.log(f'camera: {image.width}x{image.height} px, mean RGB = ({red:.0f}, {green:.0f}, {blue:.0f}), age {sensors.camera_age_s:.2f} s')
        if not self._saved:
            import cv2                                              # OpenCV is part of the container image
            cv2.imwrite('/tmp/front_camera.png', image.rgb[:, :, ::-1])   # OpenCV writes BGR
            self._saved = True
            self.log('saved /tmp/front_camera.png')
        return STOP
