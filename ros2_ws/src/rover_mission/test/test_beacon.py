"""Beacon coordinate convention and signal availability (ROS convention: 0 = ahead, positive = to the left)."""

import math

import pytest

from rover_mission.beacon import Beacon
from rover_mission.geometry import distance_m, relative_bearing_rad, wrap_angle
from rover_mission.mission_definition import BEACON_ALWAYS, BEACON_NONE, BEACON_UNTIL_REGION, BeaconSpec, Target

GOAL = Target(id='goal', model='station', x_m=4.0, y_m=0.0, z_m=0.0)


@pytest.mark.parametrize('yaw, expected', [
    (0.0, 0.0),                       # facing +x, goal at +x: straight ahead
    (math.pi / 2, -math.pi / 2),      # facing +y: the goal is to the right
    (-math.pi / 2, math.pi / 2),      # facing -y: the goal is to the left
    (math.pi, math.pi),               # facing away: behind
])
def test_bearing_follows_the_ros_convention(yaw, expected):
    error_rad = math.remainder(relative_bearing_rad(0.0, 0.0, yaw, GOAL) - expected, math.tau)       # +-pi are the same direction
    assert error_rad == pytest.approx(0.0, abs=1e-9)


def test_bearing_is_independent_of_the_rover_position_along_the_line_of_sight():
    assert relative_bearing_rad(-3.0, 0.0, 0.0, GOAL) == pytest.approx(0.0)


@pytest.mark.parametrize('angle', [0.0, 1.0, 3.5, -3.5, 7.0, -7.0, 2 * math.pi])
def test_wrap_angle_stays_within_pi_and_keeps_the_direction(angle):
    wrapped = wrap_angle(angle)
    assert -math.pi <= wrapped <= math.pi
    assert math.cos(wrapped) == pytest.approx(math.cos(angle)) and math.sin(wrapped) == pytest.approx(math.sin(angle))


def test_always_mode_gives_the_bearing_everywhere():
    beacon = Beacon(BeaconSpec(mode=BEACON_ALWAYS), GOAL)
    assert beacon.bearing(0.0, 0.0, 0.0) == pytest.approx(0.0)
    assert beacon.bearing(3.9, 0.0, 0.0) == pytest.approx(0.0)          # right next to the goal: still available


def test_none_mode_is_always_unavailable():
    assert Beacon(BeaconSpec(mode=BEACON_NONE), None).bearing(0.0, 0.0, 0.0) is None


def test_until_region_is_latched_after_entering():
    beacon = Beacon(BeaconSpec(mode=BEACON_UNTIL_REGION, cutoff_radius_m=2.0), GOAL)
    assert beacon.bearing(1.9, 0.0, 0.0) is not None                    # 2.1 m from the goal: outside the region
    assert beacon.bearing(2.5, 0.0, 0.0) is None                        # 1.5 m: inside, signal off
    assert beacon.bearing(0.0, 0.0, 0.0) is None                        # back outside: stays off (no flicker at the boundary)


def test_reset_restores_the_signal():
    beacon = Beacon(BeaconSpec(mode=BEACON_UNTIL_REGION, cutoff_radius_m=2.0), GOAL)
    beacon.bearing(3.0, 0.0, 0.0)
    beacon.reset()
    assert beacon.bearing(0.0, 0.0, 0.0) is not None


def test_noise_is_off_by_default_and_reproducible_when_configured():
    clean = Beacon(BeaconSpec(mode=BEACON_ALWAYS), GOAL)
    assert clean.bearing(0.0, 0.0, 0.3) == clean.bearing(0.0, 0.0, 0.3)
    noisy = BeaconSpec(mode=BEACON_ALWAYS, bearing_noise_std_rad=0.1, seed=5)
    first = [Beacon(noisy, GOAL).bearing(0.0, 0.0, 0.0) for _ in range(3)]
    assert first[0] == first[1] == first[2] != 0.0                      # same seed, same first sample


def test_distance_is_not_part_of_the_bearing():
    near, far = Beacon(BeaconSpec(mode=BEACON_ALWAYS), GOAL), Beacon(BeaconSpec(mode=BEACON_ALWAYS), GOAL)
    assert near.bearing(3.0, 0.0, 0.0) == far.bearing(-5.0, 0.0, 0.0)
    assert distance_m(3.0, 0.0, GOAL) == pytest.approx(1.0)
