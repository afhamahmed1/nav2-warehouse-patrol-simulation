import math
from pathlib import Path

import pytest
from warehouse_patrol.route import load_route

CONFIG = Path(__file__).parents[1] / 'config'


def write(tmp_path, text):
    path = tmp_path / 'route.yaml'
    path.write_text(text)
    return path


def test_included_route_loads_and_returns_to_the_dock():
    route = load_route(CONFIG / 'route.yaml')
    assert route.waypoints[-1].name == route.start.name
    assert (route.waypoints[-1].x, route.waypoints[-1].y) == (route.start.x, route.start.y)


def test_yaw_is_converted_to_radians(tmp_path):
    path = write(tmp_path, """
start: {name: a, x: 0, y: 0}
waypoints: [{name: b, x: 1, y: 2, yaw: 90}]
""")
    route = load_route(path)
    assert route.start.yaw == 0
    assert route.waypoints[0].yaw == pytest.approx(math.pi / 2)


@pytest.mark.parametrize('text, message', [
    ('start: {name: a, x: 0, y: 0}\nwaypoints: []', 'at least one waypoint'),
    ('start: {name: a, x: 0, y: 0}\nwaypoints: [{name: b, x: 1}]', 'missing: y'),
    ('start: {name: a, x: 0, y: 0}\nmax_failures: 0\nwaypoints: [{name: b, x: 1, y: 1}]',
     'max_failures'),
    ('start: {name: a, x: 0, y: 0}\ntimeout: 0\nwaypoints: [{name: b, x: 1, y: 1}]', 'timeout'),
])
def test_bad_routes_are_rejected(tmp_path, text, message):
    with pytest.raises(ValueError, match=message):
        load_route(write(tmp_path, text))
