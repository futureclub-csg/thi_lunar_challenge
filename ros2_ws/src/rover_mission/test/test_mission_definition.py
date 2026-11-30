"""Mission files: loading, lookup and validation. Also validates every mission shipped with the package."""

from pathlib import Path

import pytest
import yaml

from rover_mission.mission_definition import MissionError, find_mission, list_missions, load_mission

SHIPPED = Path(__file__).resolve().parents[1] / 'missions'

VALID = {
    'id': 'x', 'number': 9, 'level': 1, 'title': 'T', 'summary': 'S', 'time_limit_s': 60,
    'spawn': {'x_m': 0.0, 'y_m': 0.0, 'yaw_rad': 0.0},
    'targets': [{'id': 'goal', 'model': 'station', 'x_m': 3.0, 'y_m': 0.0, 'z_m': 0.0}],
    'goal': 'goal', 'beacon': {'mode': 'always'}, 'arrival_indicator_radius_m': 1.0, 'success': {'kind': 'arrive'},
}


def write(tmp_path, **changes):
    raw = {**VALID, **changes}
    path = tmp_path / 'm.yaml'
    path.write_text(yaml.safe_dump(raw))
    return path


def test_valid_mission_loads(tmp_path):
    mission = load_mission(write(tmp_path))
    assert mission.goal.x_m == 3.0 and mission.beacon.mode == 'always'


@pytest.mark.parametrize('changes, message', [
    ({'level': 4}, 'level'),
    ({'goal': 'nowhere'}, 'goal'),
    ({'beacon': {'mode': 'sometimes'}}, 'beacon mode'),
    ({'beacon': {'mode': 'until_region'}}, 'cutoff_radius_m'),
    ({'beacon': {'mode': 'always', 'cutoff_radius_m': 2.0}}, 'cutoff_radius_m'),
    ({'success': {'kind': 'win'}}, 'success kind'),
    ({'level': 2}, 'Level 1 only'),                    # the arrival indication must not replace visual navigation
    ({'targets': [VALID['targets'][0], VALID['targets'][0]]}, 'unique'),
    ({'success': {'kind': 'arrive', 'colour': 1}}, 'unknown field'),
    ({'goal': None}, 'need a goal'),
])
def test_invalid_missions_are_rejected_with_a_clear_message(tmp_path, changes, message):
    with pytest.raises(MissionError, match=message):
        load_mission(write(tmp_path, **changes))


def test_lookup_by_id_and_by_number():
    assert find_mission(SHIPPED, '1').number == 1
    first = list_missions(SHIPPED)[0]
    assert find_mission(SHIPPED, first.id) == first
    with pytest.raises(MissionError, match='available'):
        find_mission(SHIPPED, 'nope')


def test_shipped_missions_are_consistent():
    missions = list_missions(SHIPPED)
    assert [m.number for m in missions] == list(range(1, len(missions) + 1))
    assert len({m.id for m in missions}) == len(missions)
    for m in missions:
        assert (m.beacon.mode == 'none') == (m.level == 3), 'Level 3 has no beacon, Levels 1 and 2 have one'
        assert (m.arrival_indicator_radius_m is not None) == (m.level == 1), 'only Level 1 has the arrival indication'
