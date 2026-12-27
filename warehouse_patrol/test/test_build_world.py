from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from warehouse_patrol.build_world import (
    FREE, make_map, make_world, OCCUPIED, RESOLUTION, write_map,
)
from warehouse_patrol.route import load_route
import yaml

PACKAGE = Path(__file__).parents[1]
LAYOUT = yaml.safe_load((PACKAGE / 'config' / 'layout.yaml').read_text())
ROBOT_RADIUS = 0.22


def pixel_at(x, y):
    pixels, origin = make_map(LAYOUT)
    column = int((x - origin[0]) / RESOLUTION)
    row = len(pixels) - 1 - int((y - origin[1]) / RESOLUTION)
    return pixels[row][column]


def test_shelves_are_on_the_map():
    for shelf in LAYOUT['shelves']:
        assert pixel_at(shelf['x'], shelf['y']) == OCCUPIED


def test_surprise_obstacles_are_in_the_world_but_not_on_the_map():
    names = {model.get('name') for model in ET.fromstring(make_world(LAYOUT)).iter('model')}
    for box in LAYOUT['surprise_obstacles']:
        assert box['name'] in names
        assert pixel_at(box['x'], box['y']) == FREE


def test_forklift_track_is_clear_and_not_on_the_map():
    lift = LAYOUT['forklift']
    south, north = lift['y_min'] - lift['width'] / 2, lift['y_max'] + lift['width'] / 2
    west = lift['x'] - lift['length'] / 2
    for y in (south, lift['y_min'], lift['y_max'], north):
        assert pixel_at(lift['x'], y) == FREE
    for box in LAYOUT['shelves'] + LAYOUT['surprise_obstacles']:
        beside = abs(lift['x'] - box['x']) > (lift['length'] + box['length']) / 2
        assert beside, box['name']
    # Leave the robot twice its own width to pass on the west side
    assert west + LAYOUT['size'][0] / 2 > 4 * ROBOT_RADIUS


def test_saved_files_match_the_layout(tmp_path):
    """Fails if layout.yaml changed but build_world was not run again."""
    assert (PACKAGE / 'worlds' / 'warehouse.sdf').read_text() == make_world(LAYOUT)
    write_map(*make_map(LAYOUT), tmp_path)
    for name in ('warehouse.pgm', 'warehouse.yaml'):
        assert (PACKAGE / 'maps' / name).read_bytes() == (tmp_path / name).read_bytes()


@pytest.mark.parametrize(
    'waypoint', load_route(PACKAGE / 'config' / 'route.yaml').waypoints, ids=lambda w: w.name
)
def test_robot_fits_at_every_waypoint(waypoint):
    boxes = LAYOUT['shelves'] + LAYOUT['surprise_obstacles']
    length, width = LAYOUT['size']
    assert abs(waypoint.x) + ROBOT_RADIUS < length / 2
    assert abs(waypoint.y) + ROBOT_RADIUS < width / 2
    for box in boxes:
        dx = max(abs(waypoint.x - box['x']) - box['length'] / 2, 0)
        dy = max(abs(waypoint.y - box['y']) - box['width'] / 2, 0)
        assert (dx ** 2 + dy ** 2) ** 0.5 > ROBOT_RADIUS
