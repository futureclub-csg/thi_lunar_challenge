#!/usr/bin/env python3
"""Motion command gate: the single writer to the rover's drive controller.

``/cmd_vel`` (geometry_msgs/Twist) from any source  ->  gate  ->  ``/diff_drive_controller/cmd_vel`` (TwistStamped)

Velocity and acceleration limits are NOT enforced here. They are enforced for every command, whichever node produced it, by
the drive controller itself (``config/rover_controllers.yaml``: speed limits and the 0.5 m/s^2 acceleration limit). The gate
only decides *whether* a command is valid and fresh, and commands zero velocity otherwise (the controller then brings the
rover to rest with its own acceleration limit):

    * no command arrived for ``command_timeout_s``  (autonomy process ended or crashed, communication lost)
    * a command contains a non-finite value
    * more than one node publishes ``/cmd_vel``       (for example manual control and autonomy at the same time:
                                                      conflicting commands would make the rover jitter)

The gate publishes a continuous command stream, so a dead gate is noticed by the drive controller's own command timeout.
It does not avoid obstacles and does not interpret commands.
"""

import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class MotionCommandGate(Node):
    def __init__(self, parameter_overrides=None) -> None:
        super().__init__('motion_command_gate', parameter_overrides=parameter_overrides)
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('publish_rate_hz', 50.0)

        def p(name):
            return self.get_parameter(name).value

        self.input_topic = p('input_topic')
        self.timeout_s = float(p('command_timeout_s'))
        self.period_s = 1.0 / float(p('publish_rate_hz'))

        self.requested = (0.0, 0.0)                # linear.x, angular.z of the last valid command
        self.last_rx_s = None                      # node-clock time of the last valid command
        self.conflict = ''
        self._reason = ''
        self._last_warn = {}

        self.pub = self.create_publisher(TwistStamped, p('output_topic'), 10)
        self.create_subscription(Twist, self.input_topic, self._on_command, 10)
        self.create_timer(self.period_s, self._tick)
        self.create_timer(0.2, self._check_conflict)
        self.get_logger().info(f'gating {self.input_topic} -> {p("output_topic")} (timeout {self.timeout_s:.1f} s)')

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_command(self, msg: Twist) -> None:
        values = (msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z)
        if not all(math.isfinite(x) for x in values):
            self.requested = (0.0, 0.0)
            self._warn('invalid', 2.0, 'received a non-finite velocity command: stopping')
            self.last_rx_s = None
            return
        self.requested = (msg.linear.x, msg.angular.z)
        self.last_rx_s = self._now_s()

    def _check_conflict(self) -> None:
        # Count publisher endpoints, not node names: two processes of the same node (for example autonomy started twice)
        # are a conflict too.
        infos = self.get_publishers_info_by_topic(self.input_topic)
        names = sorted(f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in infos)
        self.conflict = ', '.join(names) if len(infos) > 1 else ''
        if self.conflict:
            self._warn('conflict', 2.0,
                       f'{len(infos)} publishers on {self.input_topic} ({self.conflict}): stopping. '
                       f'Run only one command source (manual control OR autonomy).')

    def _warn(self, key: str, period_s: float, message: str) -> None:
        now = self._now_s()
        if now - self._last_warn.get(key, -1e9) >= period_s:
            self._last_warn[key] = now
            self.get_logger().warning(message)

    def _tick(self) -> None:
        fresh = self.last_rx_s is not None and self._now_s() - self.last_rx_s <= self.timeout_s
        if fresh and not self.conflict:
            v, w = self.requested
            self._reason = ''
        else:
            v = w = 0.0
            reason = 'conflicting command publishers' if self.conflict else 'no command'
            if self._reason != reason and any(self.requested):
                self.get_logger().info(f'stopping rover: {reason}')
            self._reason = reason
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()      # simulation time: the drive controller's command timeout compares it to its own clock
        out.header.frame_id = 'base_link'
        out.twist.linear.x = float(v)
        out.twist.angular.z = float(w)
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = MotionCommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
