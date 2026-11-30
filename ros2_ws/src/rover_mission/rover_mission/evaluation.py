"""Trusted mission evaluation (training): decides from ground truth whether a mission is completed. Plain Python, no ROS.

Everything is measured in simulation time. Success is *geometric* (position, speed, heading): it shows that the rover reached
the target, not which sensor or algorithm was used to get there. Scoring is not part of this module.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Dict, List, Optional

from rover_mission.geometry import distance_m, relative_bearing_rad
from rover_mission.mission_definition import SUCCESS_COLLECT, SUCCESS_ORIENT, Mission, Target

# The mission clock starts with the rover's first motion, but only after the rover has been at rest: spawning, a restart or a
# residual velocity must not start the clock (or complete the mission) before the participant's code acts.
REST_SPEED_MPS, REST_TURN_RATE_RADPS, REST_HOLD_S = 0.02, 0.02, 1.0
MOTION_START_SPEED_MPS, MOTION_START_TURN_RATE_RADPS = 0.05, 0.1
MOTION_WINDOW_S = 0.25                      # speed and turn rate = change over this window (pose samples are noisy at 60 Hz)
OVERTURN_TILT_RAD = math.radians(60.0)      # roll or pitch beyond this for OVERTURN_HOLD_S = overturned (the rover cannot recover)
OVERTURN_HOLD_S = 0.5
# Collision = "blocked": the wheels drive forward but the rover does not move. Contacts are not sensed; this is inferred from the
# state. Only while driving roughly straight: a skid-steer rover turning at 1 rad/s slips so much that its ground speed lags the
# wheel odometry by more than half without touching anything.
BLOCKED_WHEEL_SPEED_MPS = 0.15
BLOCKED_MAX_TURN_RATE_RADPS = 0.3
BLOCKED_GROUND_SPEED_RATIO = 0.3
BLOCKED_HOLD_S = 0.7
COLLISION_REFRACTORY_S = 3.0                # one obstacle contact is one event
TRACK_PERIOD_S = 1.0                        # the report keeps the rover's track at this resolution
NOTE = 'Success is geometric (position, speed, heading); it does not show which sensor or algorithm was used.'


class Outcome(str, Enum):
    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    TIMEOUT = 'timeout'
    OVERTURNED = 'overturned'


@dataclass(frozen=True)
class RoverSample:
    """True rover state at one instant (trusted side). Angles in radians, ``yaw_rad`` counter-clockwise."""
    t_s: float
    x_m: float
    y_m: float
    z_m: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    wheel_speed_mps: float                  # forward speed from the wheel odometry
    wheel_turn_rate_radps: float            # turn rate from the wheel odometry


@dataclass(frozen=True)
class MissionEvent:
    t_s: float                              # simulation time since the mission started
    kind: str                               # target_reached | collision | overturned | timeout | succeeded
    detail: str = ''


class _Hold:
    """True once a condition has held continuously for ``duration_s`` of simulation time."""

    def __init__(self, duration_s: float) -> None:
        self._duration_s = duration_s
        self._since_s: Optional[float] = None

    def update(self, condition: bool, t_s: float) -> bool:
        if not condition:
            self._since_s = None
            return False
        self._since_s = t_s if self._since_s is None else self._since_s
        return t_s - self._since_s >= self._duration_s


class MissionEvaluator:
    def __init__(self, mission: Mission) -> None:
        self._mission = mission
        criterion = mission.success
        self._holds: Dict[str, _Hold] = {t.id: _Hold(criterion.dwell_s) for t in mission.targets}
        self._rest = _Hold(REST_HOLD_S)
        self._overturn = _Hold(OVERTURN_HOLD_S)
        self._blocked = _Hold(BLOCKED_HOLD_S)
        self._candidates: List[Target] = [mission.goal] if criterion.kind != SUCCESS_COLLECT else list(mission.targets)
        self._required = (criterion.required_targets or len(mission.targets)) if criterion.kind == SUCCESS_COLLECT else 1
        self.outcome = Outcome.RUNNING
        self.events: List[MissionEvent] = []
        self.reached: Dict[str, float] = {}         # target id -> mission time of the (first and only) arrival
        self._armed = False                         # the rover has been at rest; the next motion starts the clock
        self._t_start_s: Optional[float] = None
        self._history: Deque[RoverSample] = deque()
        self._last: Optional[RoverSample] = None
        self._last_collision_s = -math.inf
        self._path_length_m = 0.0
        self._track: List[List[float]] = []             # [mission time, x, y, yaw] once per TRACK_PERIOD_S

    @property
    def started(self) -> bool:
        return self._t_start_s is not None

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def elapsed_s(self) -> float:
        return 0.0 if self._last is None or self._t_start_s is None else self._last.t_s - self._t_start_s

    def update(self, sample: RoverSample) -> None:
        previous, self._last = self._last, sample
        speed, turn_rate = self._motion(sample)
        if self.outcome is not Outcome.RUNNING:
            return
        if not self.started:
            self._start_on_first_motion(sample, speed, turn_rate)
            return
        self._path_length_m += math.hypot(sample.x_m - previous.x_m, sample.y_m - previous.y_m)
        if not self._track or self.elapsed_s - self._track[-1][0] >= TRACK_PERIOD_S:
            self._track.append([round(self.elapsed_s, 2), round(sample.x_m, 3), round(sample.y_m, 3), round(sample.yaw_rad, 3)])
        if self.elapsed_s >= self._mission.time_limit_s:
            self._finish(Outcome.TIMEOUT, 'timeout', f'time limit {self._mission.time_limit_s:.0f} s')
        elif self._overturn.update(max(abs(sample.roll_rad), abs(sample.pitch_rad)) > OVERTURN_TILT_RAD, sample.t_s):
            self._finish(Outcome.OVERTURNED, 'overturned', 'roll or pitch beyond 60 degrees')
        else:
            self._detect_collision(sample, speed)
            self._check_success(sample, speed)

    def _start_on_first_motion(self, sample: RoverSample, speed: float, turn_rate: float) -> None:
        if not self._armed:
            self._armed = self._rest.update(speed < REST_SPEED_MPS and turn_rate < REST_TURN_RATE_RADPS, sample.t_s)
        elif math.isfinite(speed) and (speed > MOTION_START_SPEED_MPS or turn_rate > MOTION_START_TURN_RATE_RADPS):
            # not finite = the motion window is not filled yet (for example after a gap in the pose stream): unknown, not motion
            self._t_start_s = sample.t_s

    def _motion(self, sample: RoverSample) -> tuple:
        """Ground speed and turn rate over the last ``MOTION_WINDOW_S``; ``(inf, inf)`` until the window is filled."""
        self._history.append(sample)
        while sample.t_s - self._history[0].t_s > MOTION_WINDOW_S:
            self._history.popleft()
        oldest = self._history[0]
        dt = sample.t_s - oldest.t_s
        if dt < 0.5 * MOTION_WINDOW_S:
            return math.inf, math.inf
        return (math.hypot(sample.x_m - oldest.x_m, sample.y_m - oldest.y_m) / dt,
                abs(math.remainder(sample.yaw_rad - oldest.yaw_rad, math.tau)) / dt)

    def _detect_collision(self, sample: RoverSample, ground_speed_mps: float) -> None:
        blocked = (abs(sample.wheel_speed_mps) > BLOCKED_WHEEL_SPEED_MPS
                   and abs(sample.wheel_turn_rate_radps) < BLOCKED_MAX_TURN_RATE_RADPS
                   and ground_speed_mps < BLOCKED_GROUND_SPEED_RATIO * abs(sample.wheel_speed_mps))
        if self._blocked.update(blocked, sample.t_s) and sample.t_s - self._last_collision_s > COLLISION_REFRACTORY_S:
            self._last_collision_s = sample.t_s
            self._record('collision', f'wheels turning but the rover is not moving, at ({sample.x_m:.1f}, {sample.y_m:.1f}) m')

    def _check_success(self, sample: RoverSample, ground_speed_mps: float) -> None:
        criterion = self._mission.success
        for target in self._candidates:
            if target.id in self.reached:
                continue                                    # a target counts once
            if criterion.kind == SUCCESS_ORIENT:
                condition = abs(relative_bearing_rad(sample.x_m, sample.y_m, sample.yaw_rad, target)) <= criterion.heading_tolerance_rad
            else:
                condition = (distance_m(sample.x_m, sample.y_m, target) <= criterion.arrival_radius_m
                             and ground_speed_mps <= criterion.stop_speed_mps)
            if self._holds[target.id].update(condition, sample.t_s):
                self.reached[target.id] = self.elapsed_s
                self._record('target_reached', target.id)
        if len(self.reached) >= self._required:
            self._finish(Outcome.SUCCEEDED, 'succeeded', f'{len(self.reached)} of {len(self._mission.targets)} targets')

    def _record(self, kind: str, detail: str = '') -> None:
        self.events.append(MissionEvent(self.elapsed_s, kind, detail))

    def _finish(self, outcome: Outcome, kind: str, detail: str) -> None:
        self.outcome = outcome
        self._record(kind, detail)

    def report(self) -> dict:
        last = self._last
        return {
            'mission': self._mission.id, 'level': self._mission.level, 'outcome': self.outcome.value,
            'elapsed_sim_s': round(self.elapsed_s, 2), 'time_limit_s': self._mission.time_limit_s,
            'targets_reached': [{'id': i, 't_s': round(t, 2)} for i, t in self.reached.items()],
            'targets_total': len(self._mission.targets),
            'collisions': sum(e.kind == 'collision' for e in self.events),
            'path_length_m': round(self._path_length_m, 2),
            'events': [{'t_s': round(e.t_s, 2), 'kind': e.kind, 'detail': e.detail} for e in self.events],
            'final_state': None if last is None else {
                'x_m': round(last.x_m, 3), 'y_m': round(last.y_m, 3), 'yaw_rad': round(last.yaw_rad, 3),
                'roll_rad': round(last.roll_rad, 3), 'pitch_rad': round(last.pitch_rad, 3)},
            'track': self._track,
            'note': NOTE,
        }
