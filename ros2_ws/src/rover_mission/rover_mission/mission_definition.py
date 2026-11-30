"""Training mission definitions: declarative YAML files, validated when loaded.

A mission fixes the rover's start pose, the targets (scientific stations), what the beacon signals, and how the trusted evaluator
decides success. It contains no algorithm and no world geometry: the terrain stays the validated ``luna_training_scene_02``.
Plain Python, no ROS dependency.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

BEACON_ALWAYS = 'always'                  # Level 1: the direction is available during the whole mission
BEACON_UNTIL_REGION = 'until_region'      # Level 2: unavailable (for good) once the rover is within ``cutoff_radius_m`` of the goal
BEACON_NONE = 'none'                      # Level 3: never available
BEACON_MODES = (BEACON_ALWAYS, BEACON_UNTIL_REGION, BEACON_NONE)

SUCCESS_ORIENT = 'orient'                 # face the goal: heading error below the tolerance for ``dwell_s``
SUCCESS_ARRIVE = 'arrive'                 # stop within ``arrival_radius_m`` of the goal for ``dwell_s``
SUCCESS_COLLECT = 'collect'               # stop at ``required_targets`` distinct targets, each for ``dwell_s``
SUCCESS_KINDS = (SUCCESS_ORIENT, SUCCESS_ARRIVE, SUCCESS_COLLECT)


class MissionError(ValueError):
    """A mission file is invalid; the message names the file and the problem."""


@dataclass(frozen=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class Target:
    """A scientific station: Gazebo model name and its pose on the terrain (``z_m`` = ground height at the base)."""
    id: str
    model: str
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class BeaconSpec:
    mode: str = BEACON_NONE
    cutoff_radius_m: Optional[float] = None
    rate_hz: float = 10.0
    bearing_noise_std_rad: float = 0.0    # the training beacon is noise free; kept configurable for later experiments
    seed: int = 0


@dataclass(frozen=True)
class SuccessCriterion:
    kind: str
    arrival_radius_m: float = 1.0
    stop_speed_mps: float = 0.05
    dwell_s: float = 1.5
    heading_tolerance_rad: float = math.radians(5.0)
    required_targets: Optional[int] = None            # collect: how many distinct targets; None = all


@dataclass(frozen=True)
class Mission:
    id: str
    number: int
    level: int
    title: str
    summary: str
    spawn: Pose2D
    time_limit_s: float
    targets: Tuple[Target, ...]
    goal_id: Optional[str]                  # the target the beacon points to and ``orient`` / ``arrive`` refer to
    beacon: BeaconSpec
    arrival_indicator_radius_m: Optional[float]   # Level 1 proximity indication (``/target/arrived``); None = no indication
    success: SuccessCriterion

    def target(self, target_id: str) -> Target:
        return next(t for t in self.targets if t.id == target_id)

    @property
    def goal(self) -> Optional[Target]:
        return None if self.goal_id is None else self.target(self.goal_id)


def _require(condition: bool, path: Path, message: str) -> None:
    if not condition:
        raise MissionError(f'{path.name}: {message}')


def _build(raw: Dict, path: Path) -> Mission:
    try:
        spawn = Pose2D(**raw['spawn'])
        targets = tuple(Target(**t) for t in raw.get('targets', []))
        beacon = BeaconSpec(**raw.get('beacon', {}))
        success = SuccessCriterion(**raw['success'])
        indicator = raw.get('arrival_indicator_radius_m')
        mission = Mission(
            id=raw['id'], number=int(raw['number']), level=int(raw['level']), title=raw['title'], summary=raw['summary'].strip(),
            spawn=spawn, time_limit_s=float(raw['time_limit_s']), targets=targets, goal_id=raw.get('goal'), beacon=beacon,
            arrival_indicator_radius_m=indicator, success=success)
    except (KeyError, TypeError) as exc:
        raise MissionError(f'{path.name}: missing or unknown field ({exc})') from exc

    ids = [t.id for t in targets]
    _require(len(set(ids)) == len(ids), path, 'target ids must be unique')
    _require(mission.level in (1, 2, 3), path, 'level must be 1, 2 or 3')
    _require(beacon.mode in BEACON_MODES, path, f'beacon mode must be one of {BEACON_MODES}')
    _require(success.kind in SUCCESS_KINDS, path, f'success kind must be one of {SUCCESS_KINDS}')
    _require(mission.goal_id is None or mission.goal_id in ids, path, 'goal must name a target')
    needs_goal = beacon.mode != BEACON_NONE or success.kind != SUCCESS_COLLECT or indicator is not None
    _require(not needs_goal or mission.goal_id is not None, path, 'beacon, arrival indication, orient and arrive need a goal')
    _require((beacon.mode == BEACON_UNTIL_REGION) == (beacon.cutoff_radius_m is not None), path,
             'cutoff_radius_m belongs to (and is required by) beacon mode until_region')
    _require(success.kind != SUCCESS_COLLECT or len(targets) >= (success.required_targets or 1), path, 'not enough targets')
    _require(indicator is None or mission.level == 1, path, 'the arrival indication exists in Level 1 only')
    return mission


def load_mission(path: Path) -> Mission:
    with open(path) as f:
        return _build(yaml.safe_load(f), path)


def list_missions(directory: Path) -> List[Mission]:
    """All missions in ``directory``, ordered by mission number."""
    return sorted((load_mission(p) for p in directory.glob('*.yaml')), key=lambda m: m.number)


def find_mission(directory: Path, key: str) -> Mission:
    """Look a mission up by id (``l1_direct``) or number (``2``)."""
    missions = list_missions(directory)
    for mission in missions:
        if key in (mission.id, str(mission.number)):
            return mission
    raise MissionError(f'unknown mission {key!r}; available: ' + ', '.join(f'{m.number} = {m.id}' for m in missions))
