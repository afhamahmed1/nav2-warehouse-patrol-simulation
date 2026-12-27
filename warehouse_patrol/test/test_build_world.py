from collections import deque
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from warehouse_patrol.build_world import (
    FREE, make_map, make_world, OCCUPIED, on_the_map, RESOLUTION, write_map,
)
from warehouse_patrol.route import load_route
import yaml

PACKAGE = Path(__file__).parents[1]
LAYOUT = yaml.safe_load((PACKAGE / 'config' / 'layout.yaml').read_text())
ROUTE = load_route(PACKAGE / 'config' / 'route.yaml')
PIXELS, ORIGIN = make_map(LAYOUT)
FALLEN = [box for accident in LAYOUT['accidents'] for box in accident.get('boxes', [])]
ROBOT_RADIUS = 0.22


def pixel_at(x, y):
    column = int((x - ORIGIN[0]) / RESOLUTION)
    row = len(PIXELS) - 1 - int((y - ORIGIN[1]) / RESOLUTION)
    return PIXELS[row][column]


def gap(x, y, box):
    """Return the distance from a point to a box."""
    return math.hypot(
        max(abs(x - box['x']) - box['length'] / 2, 0),
        max(abs(y - box['y']) - box['width'] / 2, 0),
    )


def test_the_map_shows_what_it_should():
    for box in [*LAYOUT['inner_walls'], *LAYOUT['shelves'], *LAYOUT['fixtures']]:
        assert pixel_at(box['x'], box['y']) == OCCUPIED, box['name']


def test_surprises_are_in_the_world_but_not_on_the_map():
    names = {model.get('name') for model in ET.fromstring(make_world(LAYOUT)).iter('model')}
    for box in LAYOUT['surprise_obstacles']:
        assert box['name'] in names
        assert pixel_at(box['x'], box['y']) == FREE, box['name']
    for box in FALLEN:
        assert pixel_at(box['x'], box['y']) == FREE


@pytest.mark.parametrize('mover', LAYOUT['movers'], ids=lambda mover: mover['name'])
def test_moving_things_never_touch_anything(mover):
    size = math.hypot(mover['length'], mover['width']) / 2
    (x, y), (to_x, to_y) = mover['from'], mover['to']
    for i in range(101):
        here = x + (to_x - x) * i / 100, y + (to_y - y) * i / 100
        for box in [*on_the_map(LAYOUT), *LAYOUT['surprise_obstacles'], *FALLEN]:
            assert gap(*here, box) > size


def test_accidents_make_sense():
    movers = {mover['name'] for mover in LAYOUT['movers']}
    for accident in LAYOUT['accidents']:
        assert accident['seconds'] >= 0
        assert accident.get('stops') in {None, *movers}


def test_saved_files_match_the_layout(tmp_path):
    """Fails if layout.yaml changed but build_world was not run again."""
    assert (PACKAGE / 'worlds' / 'warehouse.sdf').read_text() == make_world(LAYOUT)
    write_map(PIXELS, ORIGIN, tmp_path)
    for name in ('warehouse.pgm', 'warehouse.yaml'):
        assert (PACKAGE / 'maps' / name).read_bytes() == (tmp_path / name).read_bytes()


def test_every_waypoint_can_be_reached_even_with_every_accident_at_once():
    boxes = [*on_the_map(LAYOUT), *LAYOUT['surprise_obstacles'], *FALLEN]
    step = 0.1
    room = ROBOT_RADIUS + 0.08

    def cell(x, y):
        return round(x / step), round(y / step)

    start = cell(ROUTE.start.x, ROUTE.start.y)
    seen, queue = {start}, deque([start])
    while queue:
        column, row = queue.popleft()
        for near in (column + 1, row), (column - 1, row), (column, row + 1), (column, row - 1):
            if near not in seen:
                x, y = near[0] * step, near[1] * step
                if all(gap(x, y, box) > room for box in boxes):
                    seen.add(near)
                    queue.append(near)
    for waypoint in ROUTE.waypoints:
        assert cell(waypoint.x, waypoint.y) in seen, waypoint.name
