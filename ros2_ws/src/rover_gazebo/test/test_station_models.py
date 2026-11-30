"""Science station models: physically consistent (collision = visual), distinct, and with a readable ArUco marker."""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

MODELS = Path(__file__).resolve().parents[1] / 'models'
STATIONS = sorted(p.name for p in MODELS.glob('science_station_*'))


def elements(model: str, tag: str) -> dict:
    """``{part name: (geometry type, numeric parameters, pose)}`` of all visuals or collisions of a model."""
    result = {}
    for part in ET.parse(MODELS / model / 'model.sdf').getroot().iter(tag):
        shape = part.find('geometry')[0]
        numbers = tuple(float(x) for x in ' '.join(shape.itertext()).split())
        result[part.get('name')] = (shape.tag, numbers, part.find('pose').text.strip())
    return result


def lowest_point_m(shape: str, numbers: tuple, pose: str) -> float:
    z = float(pose.split()[2])
    if shape == 'cylinder':                  # parameters: radius, length
        return z - numbers[1] / 2
    return z - (numbers[2] / 2 if shape == 'box' else numbers[0])       # box: size x y z; sphere: radius


def accent_colour(model: str) -> tuple:
    return tuple(float(c) for c in re.search(r'<diffuse>([\d. ]+) 1</diffuse>', (MODELS / model / 'model.sdf').read_text()).group(1).split())


def saturation(rgb: tuple) -> float:
    return (max(rgb) - min(rgb)) / max(rgb)


def test_four_stations_are_shipped():
    assert len(STATIONS) == 4


@pytest.mark.parametrize('model', STATIONS)
def test_every_visual_has_a_collision_of_the_same_geometry_and_pose(model):
    """The LiDAR sees the visual, the wheels touch the collision: they must be the same object."""
    assert elements(model, 'visual') == elements(model, 'collision') != {}


@pytest.mark.parametrize('model', STATIONS)
def test_station_is_static_and_stands_on_its_origin(model):
    assert ET.parse(MODELS / model / 'model.sdf').getroot().find('model/static').text == 'true'
    lowest = min(lowest_point_m(*part) for part in elements(model, 'collision').values())
    assert lowest == pytest.approx(0.0, abs=1e-9), 'the model must stand on z = 0 so that its pose is the ground height'


def test_stations_have_distinct_markers():
    cv2 = pytest.importorskip('cv2')
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    marker_ids = []
    for model in STATIONS:
        texture = next((MODELS / model / 'materials/textures').glob('marker_*.png'))
        _, ids, _ = cv2.aruco.detectMarkers(cv2.imread(str(texture), cv2.IMREAD_GRAYSCALE), dictionary)
        assert ids is not None and len(ids) == 1, f'{model}: the texture does not contain exactly one ArUco marker'
        assert f'marker_{int(ids[0][0])}.png' == texture.name, f'{model}: the file name must state the marker id'
        marker_ids.append(int(ids[0][0]))
    assert len(set(marker_ids)) == len(STATIONS)


def test_accent_colours_are_distinct_and_saturated_unlike_the_regolith():
    """Colour-blob detection relies on this: the grey regolith must not pass the saturation test that the stations pass."""
    colours = [accent_colour(m) for m in STATIONS]
    assert all(saturation(c) > 0.8 for c in colours) and saturation((0.52, 0.51, 0.49)) < 0.1
    distances = [sum((a - b) ** 2 for a, b in zip(c1, c2)) ** 0.5 for i, c1 in enumerate(colours) for c2 in colours[i + 1:]]
    assert min(distances) > 0.5, 'accent colours must be clearly different'
