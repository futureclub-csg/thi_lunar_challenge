#!/usr/bin/env python3
"""Mission node (trusted side): beacon, arrival indication and evaluation of a training mission.

Inputs   ground-truth poses from the simulator (``/sim/ground_truth/poses``: Gazebo's pose list, bridged as PoseArray) and wheel odometry ``/odom``
Outputs  ``/beacon/direction``  geometry_msgs/Vector3Stamped  unit vector to the goal in the rover frame, NaN = no signal
         ``/target/arrived``    std_msgs/Bool (latched)       Level 1: the rover is within the arrival radius of the goal
         ``/mission/state``     std_msgs/String (latched)     waiting | ready | running | succeeded | timeout | overturned
         ``/mission/restart``   std_srvs/Trigger              put the rover back at the start pose and restart the mission

Time comes from the pose messages (simulation time): the node does not subscribe to ``/clock``. Participants consume the three
topics like sensor data; they must not read the ground-truth topic (it exists in training only, see docs/autonomy_interface.md).
"""

import json
import math
import subprocess
from pathlib import Path
from typing import Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from rover_mission.beacon import Beacon
from rover_mission.geometry import distance_m
from rover_mission.evaluation import MissionEvaluator, Outcome, RoverSample
from rover_mission.mission_definition import Pose2D, find_mission

ROVER_MODEL = 'lunar_rover'             # name in Gazebo; entry 0 of the ground-truth pose list is always this model
SPAWN_DROP_HEIGHT_M = 0.45              # the rover is released this high above the start pose and settles onto the terrain
SETTLE_AFTER_RESTART_S = 1.5            # pose samples right after a restart show the rover still falling: ignore them
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def rpy_from_quaternion(q) -> tuple:
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return roll, pitch, yaw


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__('mission')
        self.declare_parameter('mission', '')                                  # mission id or number
        self.declare_parameter('world_name', 'luna_training_scene_02')
        self.declare_parameter('results_dir', '')
        self.declare_parameter('ground_truth_topic', '/sim/ground_truth/poses')
        self.declare_parameter('restart_pose', [float('nan')] * 3)       # x, y, yaw overriding the mission's start pose (test hook)
        self.mission = find_mission(Path(get_package_share_directory('rover_mission')) / 'missions', self.get_parameter('mission').value)
        self.beacon = Beacon(self.mission.beacon, self.mission.goal)
        self.evaluator = MissionEvaluator(self.mission)
        self._beacon_period_s = 1.0 / self.mission.beacon.rate_hz
        self._next_beacon_s = 0.0
        self._latest_pose_s = 0.0
        self._ignore_until_s = 0.0
        self._wheel_speed_mps = self._wheel_turn_rate_radps = 0.0
        self._arrived: Optional[bool] = None
        self._logged_events = 0
        self._reported = False
        self._published_state: Optional[str] = None

        self.beacon_pub = self.create_publisher(Vector3Stamped, '/beacon/direction', 10)
        self.arrived_pub = self.create_publisher(Bool, '/target/arrived', LATCHED)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.create_subscription(PoseArray, self.get_parameter('ground_truth_topic').value, self._on_poses, 10)
        self.create_subscription(Odometry, '/odom', self._on_odometry, qos_profile_sensor_data)
        self.create_service(Trigger, '/mission/restart', self._on_restart)
        self._publish_state()
        self.get_logger().info(f'mission {self.mission.number} "{self.mission.title}" (Level {self.mission.level}): '
                               f'the clock starts with the first motion of the rover; time limit {self.mission.time_limit_s:.0f} s')

    # -- inputs
    def _on_odometry(self, msg: Odometry) -> None:
        self._wheel_speed_mps, self._wheel_turn_rate_radps = msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def _on_poses(self, msg: PoseArray) -> None:
        t_s = self._latest_pose_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t_s < self._ignore_until_s:
            return
        rover = msg.poses[0]
        position, (roll, pitch, yaw) = rover.position, rpy_from_quaternion(rover.orientation)
        self._publish_beacon(msg.header.stamp, t_s, position.x, position.y, yaw)
        self._publish_arrival(position.x, position.y)
        wheel_speed, wheel_turn_rate = self._wheel_speed_mps, self._wheel_turn_rate_radps
        self.evaluator.update(RoverSample(t_s, position.x, position.y, position.z, roll, pitch, yaw, wheel_speed, wheel_turn_rate))
        self._log_new_events()
        if self.evaluator.outcome is not Outcome.RUNNING and not self._reported:
            self._report()
        self._publish_state()

    # -- outputs
    def _publish_beacon(self, stamp, t_s: float, x_m: float, y_m: float, yaw_rad: float) -> None:
        if t_s < self._next_beacon_s:
            return
        self._next_beacon_s = t_s + self._beacon_period_s
        bearing = self.beacon.bearing(x_m, y_m, yaw_rad)
        msg = Vector3Stamped()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        if bearing is None:
            msg.vector.x = msg.vector.y = msg.vector.z = math.nan
        else:
            msg.vector.x, msg.vector.y = math.cos(bearing), math.sin(bearing)
        self.beacon_pub.publish(msg)

    def _publish_arrival(self, x_m: float, y_m: float) -> None:
        radius = self.mission.arrival_indicator_radius_m
        if radius is None:
            return
        arrived = distance_m(x_m, y_m, self.mission.goal) <= radius
        if arrived != self._arrived:
            self._arrived = arrived
            self.arrived_pub.publish(Bool(data=arrived))

    def _state(self) -> str:
        """waiting = the rover is still moving, ready = at rest (the first motion starts the clock), then the evaluator's outcome."""
        if self.evaluator.started or self.evaluator.outcome is not Outcome.RUNNING:
            return self.evaluator.outcome.value
        return 'ready' if self.evaluator.armed else 'waiting'

    def _publish_state(self) -> None:
        state = self._state()
        if state != self._published_state:
            self._published_state = state
            self.state_pub.publish(String(data=state))

    def _log_new_events(self) -> None:
        for event in self.evaluator.events[self._logged_events:]:
            self.get_logger().info(f'[mission {event.t_s:6.1f} s] {event.kind} {event.detail}')
        self._logged_events = len(self.evaluator.events)

    def _report(self) -> None:
        self._reported = True
        report = self.evaluator.report()
        self.get_logger().info(f'mission {report["outcome"].upper()} after {report["elapsed_sim_s"]} s (simulation time): '
                               f'{len(report["targets_reached"])} of {report["targets_total"]} targets, {report["collisions"]} collisions')
        results_dir = self.get_parameter('results_dir').value
        if results_dir:
            Path(results_dir).mkdir(parents=True, exist_ok=True)
            (Path(results_dir) / f'{self.mission.id}.json').write_text(json.dumps(report, indent=1))
        self._publish_state()               # after the file exists: whoever sees the new state can read the result

    # -- restart
    def _on_restart(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        x, y, yaw = self.get_parameter('restart_pose').value
        pose = self.mission.spawn if math.isnan(x) else Pose2D(x, y, yaw)
        response.success = self._teleport_rover(pose)
        response.message = 'rover placed at the start pose; mission restarted' if response.success else 'could not move the rover'
        if response.success:
            self.beacon.reset()
            self.evaluator = MissionEvaluator(self.mission)
            self._arrived, self._logged_events, self._reported, self._next_beacon_s = None, 0, False, 0.0
            self._published_state = None
            self._ignore_until_s = self._latest_pose_s + SETTLE_AFTER_RESTART_S
            self._publish_state()
        return response

    def _teleport_rover(self, pose: Pose2D) -> bool:
        """Gazebo's set_pose service is not available through ros_gz_bridge in this version, hence the ``gz`` command."""
        request = (f'name: "{ROVER_MODEL}" position {{x: {pose.x_m} y: {pose.y_m} z: {SPAWN_DROP_HEIGHT_M}}} '
                   f'orientation {{z: {math.sin(pose.yaw_rad / 2)} w: {math.cos(pose.yaw_rad / 2)}}}')
        world = self.get_parameter('world_name').value
        result = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request], capture_output=True, text=True)
        return 'true' in result.stdout


def main() -> None:
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
