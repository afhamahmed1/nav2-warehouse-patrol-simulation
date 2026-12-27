import math
from pathlib import Path

import pytest
from warehouse_patrol.build_world import load_layout, make_walls
from warehouse_patrol.locate import Locator, LOST_BELOW

LAYOUT = load_layout(Path(__file__).parents[1] / 'config' / 'layout.yaml')
LOCATOR = Locator(LAYOUT)
FORKLIFT = {'x': -3.6, 'y': 0.5, 'length': 0.5, 'width': 0.6}


def beam(x, y, angle, boxes):
    """Return how far a laser beam gets before it hits a box."""
    nearest = math.inf
    for box in boxes:
        enter, leave = 0.0, math.inf
        for start, step, middle, size in (
            (x, math.cos(angle), box['x'], box['length']),
            (y, math.sin(angle), box['y'], box['width']),
        ):
            step = step or 1e-9
            sides = sorted((middle + side * size / 2 - start) / step for side in (-1, 1))
            enter, leave = max(enter, sides[0]), min(leave, sides[1])
        if enter < leave:
            nearest = min(nearest, enter)
    return nearest


def scan(pose, *extra):
    """Return the laser points a robot would see here, in the real warehouse."""
    x, y, yaw = pose
    boxes = [*make_walls(LAYOUT), *LAYOUT['shelves'], *LAYOUT['surprise_obstacles'], *extra]
    points = []
    for degrees in range(0, 360, 2):
        angle = math.radians(degrees)
        r = beam(x, y, yaw + angle, boxes)
        points.append((r * math.cos(angle), r * math.sin(angle)))
    return points


@pytest.mark.parametrize('pose', [(-4.0, -3.0, 0.0), (0.0, -1.0, 0.0), (3.8, 3.0, 2.5)])
def test_the_laser_fits_the_map_only_at_the_right_place(pose):
    x, y, yaw = pose
    points = scan(pose)
    assert LOCATOR.fit(pose, points) > 0.8
    assert LOCATOR.fit((x + 0.5, y + 0.5, yaw), points) < LOST_BELOW
    assert LOCATOR.fit((x, y, yaw + 0.3), points) < LOST_BELOW


def test_the_forklift_does_not_make_the_robot_think_it_is_lost():
    pose = (-3.0, 0.5, 1.5)
    assert LOCATOR.fit(pose, scan(pose, FORKLIFT)) > LOST_BELOW


@pytest.mark.parametrize('pose, guess', [
    ((-3.0, 0.5, 1.5), (-4.5, 2.5, 0.5)),
    ((3.8, 0.0, 1.5), (2.0, -1.0, 0.7)),
    ((-4.0, -3.0, 0.0), (-2.0, -1.0, 1.0)),
])
def test_a_lost_robot_is_found(pose, guess):
    (x, y, yaw), certain = LOCATOR.search(guess, scan(pose, FORKLIFT))
    assert math.dist((x, y), pose[:2]) < 0.1
    assert math.cos(yaw - pose[2]) > 0.99
    assert certain


@pytest.mark.parametrize('y', [-1.0, 1.0])
def test_the_robot_is_not_certain_which_aisle_it_is_in(y):
    pose = (-0.5, y, 0.0)
    _, certain = LOCATOR.search(pose, scan(pose))
    assert not certain
