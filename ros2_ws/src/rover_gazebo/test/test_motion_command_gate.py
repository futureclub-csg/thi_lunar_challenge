"""Tests of the motion command gate (the rover-side safety layer) with in-process fake command sources. Needs rclpy."""

import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist, TwistStamped          # noqa: E402
from rclpy.executors import SingleThreadedExecutor          # noqa: E402
from rclpy.parameter import Parameter                       # noqa: E402

from rover_gazebo.motion_command_gate import MotionCommandGate   # noqa: E402

RATE_HZ = 100.0


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


class Rig:
    def __init__(self, timeout_s=0.3):
        self.gate = MotionCommandGate(parameter_overrides=[
            Parameter('publish_rate_hz', value=RATE_HZ), Parameter('command_timeout_s', value=timeout_s)])
        self.node = rclpy.create_node('commander_a')
        self.other = rclpy.create_node('commander_b')
        self.pub_a = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.out = []
        self.node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
                                      lambda m: self.out.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)), 10)
        self.ex_gate, self.ex_nodes = SingleThreadedExecutor(), SingleThreadedExecutor()
        self.ex_gate.add_node(self.gate)
        self.ex_nodes.add_node(self.node)
        self.ex_nodes.add_node(self.other)
        self.extra_pub = None

    def run(self, seconds, send=None, rate_hz=20.0):
        end, nxt = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if send is not None and time.monotonic() >= nxt:
                msg = Twist()
                msg.linear.x, msg.angular.z = send
                self.pub_a.publish(msg)
                if self.extra_pub is not None:
                    self.extra_pub.publish(msg)
                nxt = time.monotonic() + 1.0 / rate_hz
            self.ex_gate.spin_once(timeout_sec=0.002)
            self.ex_nodes.spin_once(timeout_sec=0.002)

    def last(self):
        return self.out[-1][1:] if self.out else None

    def close(self):
        for ex in (self.ex_gate, self.ex_nodes):
            ex.shutdown()
        for n in (self.gate, self.node, self.other):
            n.destroy_node()


@pytest.fixture
def rig():
    made = []

    def factory(**kw):
        made.append(Rig(**kw))
        return made[-1]
    yield factory
    for r in made:
        r.close()


def test_commands_pass_through_unchanged(rig):
    r = rig()
    r.run(0.5, send=(0.3, -0.2))
    assert r.last() == pytest.approx((0.3, -0.2))


def test_output_stream_is_continuous_even_without_commands(rig):
    r = rig()
    r.run(0.6)
    assert len(r.out) > 0.6 * RATE_HZ * 0.5 and all(v == 0.0 and w == 0.0 for _, v, w in r.out)


def test_loss_of_commands_commands_zero_after_the_timeout(rig):
    """The gate commands zero; the drive controller turns that into a ramp (acceleration limit, see rover_controllers.yaml)."""
    r = rig(timeout_s=0.2)
    r.run(0.5, send=(0.6, 0.3))
    t_silent = time.monotonic()
    r.run(0.8)                                           # the source goes silent
    stopped = next(t for t, v, w in r.out if t > t_silent and (v, w) == (0.0, 0.0))
    assert stopped - t_silent == pytest.approx(0.2, abs=0.15) and r.last() == (0.0, 0.0)


@pytest.mark.parametrize('bad', [(float('nan'), 0.0), (0.0, float('inf'))])
def test_non_finite_command_stops_the_rover(rig, bad):
    r = rig()
    r.run(0.4, send=(0.3, 0.0))
    r.run(1.2, send=bad)
    assert r.last() == (0.0, 0.0)


def test_two_command_publishers_stop_the_rover_and_recovery_is_automatic(rig):
    r = rig()
    r.run(0.6, send=(0.3, 0.0))
    assert r.last() == pytest.approx((0.3, 0.0))
    r.extra_pub = r.other.create_publisher(Twist, '/cmd_vel', 10)       # a second source appears
    r.run(2.5, send=(0.3, 0.0))
    assert r.last() == (0.0, 0.0) and 'commander_a' in r.gate.conflict and 'commander_b' in r.gate.conflict
    r.other.destroy_publisher(r.extra_pub)                               # and goes away again
    r.extra_pub = None
    r.run(2.5, send=(0.3, 0.0))
    assert r.last() == pytest.approx((0.3, 0.0)) and r.gate.conflict == ''


def test_gate_does_not_limit_or_ramp_commands(rig):
    """Limits are enforced once, by the drive controller: the gate forwards valid commands exactly as received."""
    r = rig()
    r.run(0.4, send=(9.0, -9.0))
    assert r.last() == pytest.approx((9.0, -9.0))
    r.run(0.4, send=(0.0, 0.0))
    assert r.last() == (0.0, 0.0)


def test_two_processes_with_the_same_node_name_are_a_conflict(rig):
    """For example `run_autonomy.sh` started twice: both nodes are called autonomy_runtime."""
    r = rig()
    twin = rclpy.create_node('commander_a')                       # same name as the first commander
    r.ex_nodes.add_node(twin)
    r.extra_pub = twin.create_publisher(Twist, '/cmd_vel', 10)
    r.run(2.5, send=(0.3, 0.0))
    assert r.last() == (0.0, 0.0) and r.gate.conflict
    r.ex_nodes.remove_node(twin)
    twin.destroy_node()
