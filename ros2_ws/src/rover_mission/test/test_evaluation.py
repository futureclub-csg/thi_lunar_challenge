"""Mission evaluation: start, arrival, distinct counting, orientation, collisions, overturning, timeout."""

import math

import pytest

from rover_mission.evaluation import MissionEvaluator, Outcome, RoverSample
from rover_mission.mission_definition import (
    BEACON_ALWAYS, BEACON_NONE, SUCCESS_ARRIVE, SUCCESS_COLLECT, SUCCESS_ORIENT, BeaconSpec, Mission, Pose2D, SuccessCriterion, Target)

RATE_HZ = 60.0
STATIONS = (Target('a', 'station', 4.0, 0.0, 0.0), Target('b', 'station', 0.0, 4.0, 0.0), Target('c', 'station', -4.0, 0.0, 0.0))


def make_mission(kind=SUCCESS_ARRIVE, goal='a', required=None, time_limit_s=100.0) -> Mission:
    return Mission(
        id='test', number=1, level=1 if kind != SUCCESS_COLLECT else 3, title='t', summary='s', spawn=Pose2D(0.0, 0.0), time_limit_s=time_limit_s,
        targets=STATIONS, goal_id=None if kind == SUCCESS_COLLECT else goal,
        beacon=BeaconSpec(mode=BEACON_NONE if kind == SUCCESS_COLLECT else BEACON_ALWAYS), arrival_indicator_radius_m=None,
        success=SuccessCriterion(kind=kind, arrival_radius_m=1.0, stop_speed_mps=0.05, dwell_s=1.0, required_targets=required))


class Driver:
    """Feeds 60 Hz samples to an evaluator; the rover state is whatever the test sets."""

    def __init__(self, mission, x=0.0, y=0.0, yaw=0.0, settled=True):
        self.evaluator, self.t, self.x, self.y, self.yaw = MissionEvaluator(mission), 0.0, x, y, yaw
        self.roll = self.pitch = self.wheel = self.wheel_turn = 0.0
        if settled:
            self.run(1.5)                                # at rest long enough for the evaluator to be armed

    def run(self, seconds, vx=0.0, vyaw=0.0):
        for _ in range(int(seconds * RATE_HZ)):
            self.t += 1.0 / RATE_HZ
            self.x += vx * math.cos(self.yaw) / RATE_HZ
            self.y += vx * math.sin(self.yaw) / RATE_HZ
            self.yaw += vyaw / RATE_HZ
            self.evaluator.update(RoverSample(self.t, self.x, self.y, 0.3, self.roll, self.pitch, self.yaw, self.wheel, self.wheel_turn))


def test_motion_before_the_rover_has_rested_does_not_start_the_clock():
    """Spawning, a restart or residual velocity must not start the mission: the rover first has to come to rest."""
    d = Driver(make_mission(), settled=False)
    d.run(3.0, vx=0.2)                                   # moving from the first sample
    assert not d.evaluator.armed and not d.evaluator.started
    d.run(1.5)
    assert d.evaluator.armed and not d.evaluator.started
    d.run(0.5, vx=0.2)
    assert d.evaluator.started


def test_a_gap_in_the_pose_stream_does_not_start_the_clock():
    """After a stall of the simulation or the bridge the motion window is empty: that is 'unknown', not 'moving' (observed: a mission that started itself)."""
    d = Driver(make_mission())
    d.t += 0.5                                           # no pose samples for half a second
    d.run(1.0)
    assert d.evaluator.armed and not d.evaluator.started


def test_mission_clock_starts_with_the_first_motion_not_with_the_simulation():
    d = Driver(make_mission())
    d.run(5.0)
    assert not d.evaluator.started and d.evaluator.elapsed_s == 0.0
    d.run(1.0, vx=0.3)
    assert d.evaluator.started and d.evaluator.elapsed_s == pytest.approx(1.0, abs=0.2)


def test_arrival_requires_stopping_inside_the_radius_for_the_dwell_time():
    d = Driver(make_mission(), x=2.0)
    d.run(4.0, vx=0.5)                                   # drives through the radius (x 3 ... 5 around the goal) without stopping
    assert d.evaluator.outcome is Outcome.RUNNING
    d.run(0.8)                                           # stopped inside the radius, but not yet for the dwell time
    assert d.evaluator.outcome is Outcome.RUNNING
    d.run(1.0)
    assert d.evaluator.outcome is Outcome.SUCCEEDED and set(d.evaluator.reached) == {'a'}


def test_stopping_outside_the_radius_is_no_arrival():
    d = Driver(make_mission(), x=0.0)
    d.run(1.0, vx=0.5)
    d.run(5.0)
    assert d.evaluator.outcome is Outcome.RUNNING


def test_treasure_hunt_counts_each_target_once():
    d = Driver(make_mission(SUCCESS_COLLECT, required=2), x=3.0)
    d.run(0.3, vx=0.3)
    d.run(3.0)                                           # stopped at station a: counted
    assert set(d.evaluator.reached) == {'a'}
    d.run(30.0)                                          # staying (= visiting again) does not count twice
    assert list(d.evaluator.reached) == ['a'] and d.evaluator.outcome is Outcome.RUNNING
    d.x, d.y = 0.0, 3.0                                  # second, distinct station
    d.run(3.0)
    assert d.evaluator.outcome is Outcome.SUCCEEDED and set(d.evaluator.reached) == {'a', 'b'}
    assert sum(e.kind == 'target_reached' for e in d.evaluator.events) == 2


def test_orientation_needs_the_heading_held_within_the_tolerance():
    d = Driver(make_mission(SUCCESS_ORIENT), yaw=math.pi / 2)
    d.run(1.0, vyaw=-0.5)                                # turning from +90 deg towards 0 (the goal is at +x)
    assert d.evaluator.outcome is Outcome.RUNNING
    d.yaw = 0.2                                          # 11 degrees off: outside the 5 degree tolerance
    d.run(3.0)
    assert d.evaluator.outcome is Outcome.RUNNING
    d.yaw = 0.05
    d.run(1.5)
    assert d.evaluator.outcome is Outcome.SUCCEEDED


def test_blocked_wheels_are_a_collision_and_counted_once_per_contact():
    d = Driver(make_mission())
    d.run(0.5, vx=0.3)
    d.wheel = 0.4                                        # wheels turning, the rover does not move
    d.run(2.0)
    assert [e.kind for e in d.evaluator.events] == ['collision']
    d.run(4.0)                                           # a second contact later
    assert sum(e.kind == 'collision' for e in d.evaluator.events) == 2


def test_wheel_slip_while_turning_is_no_collision():
    d = Driver(make_mission())
    d.run(0.5, vx=0.3)
    d.wheel, d.wheel_turn = 0.3, 1.0                     # a skid-steer rover turning at 1 rad/s lags its wheel odometry
    d.run(3.0)
    assert not d.evaluator.events


def test_driving_normally_is_no_collision():
    d = Driver(make_mission())
    d.wheel = 0.3
    d.run(5.0, vx=0.3)
    assert not d.evaluator.events


def test_overturning_ends_the_mission():
    d = Driver(make_mission())
    d.run(0.5, vx=0.3)
    d.roll = math.radians(80)
    d.run(1.0)
    assert d.evaluator.outcome is Outcome.OVERTURNED


def test_short_tilt_spike_is_not_an_overturn():
    d = Driver(make_mission())
    d.run(0.5, vx=0.3)
    d.pitch = math.radians(70)
    d.run(0.2)
    d.pitch = 0.0
    d.run(1.0)
    assert d.evaluator.outcome is Outcome.RUNNING


def test_timeout_uses_simulation_time_since_the_start():
    d = Driver(make_mission(time_limit_s=10.0))
    d.run(100.0)                                         # never moves: the clock never started
    assert d.evaluator.outcome is Outcome.RUNNING
    d.run(12.0, vx=0.1)
    assert d.evaluator.outcome is Outcome.TIMEOUT


def test_report_contains_the_trusted_facts_and_the_geometric_note():
    d = Driver(make_mission(), x=3.0)
    d.run(0.5, vx=0.3)
    d.run(3.0)
    report = d.evaluator.report()
    assert report['outcome'] == 'succeeded' and report['targets_reached'][0]['id'] == 'a'
    assert report['final_state']['x_m'] == pytest.approx(d.x, abs=1e-3) and 'geometric' in report['note']
