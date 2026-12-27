import math
from pathlib import Path
import random

import pytest
from warehouse_patrol.build_world import load_layout, on_the_map
from warehouse_patrol.locate import Locator, LOST_BELOW

LAYOUT = load_layout(Path(__file__).parents[1] / 'config' / 'layout.yaml')
LOCATOR = Locator(LAYOUT)
FORKLIFT = {'x': -7.3, 'y': 0.5, 'length': 0.5, 'width': 0.6}
FALLEN = [box for accident in LAYOUT['accidents'] for box in accident.get('boxes', [])]
SURPRISES = [*LAYOUT['surprise_obstacles'], FORKLIFT, *FALLEN]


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


def scan(pose, surprises=SURPRISES):
    """Return the laser points a robot would see here, with every accident happening."""
    x, y, yaw = pose
    boxes = [*on_the_map(LAYOUT), *surprises]
    points = []
    for degrees in range(0, 360, 2):
        angle = math.radians(degrees)
        r = beam(x, y, yaw + angle, boxes)
        points.append((r * math.cos(angle), r * math.sin(angle)))
    return points


def random_poses(count):
    chance = random.Random(3)
    while count:
        x, y = chance.uniform(-9.6, 9.6), chance.uniform(-6.6, 6.6)
        if all(
            abs(x - box['x']) > box['length'] / 2 + 0.25
            or abs(y - box['y']) > box['width'] / 2 + 0.25
            for box in [*on_the_map(LAYOUT), *SURPRISES]
        ):
            count -= 1
            yield x, y, chance.uniform(-math.pi, math.pi)


@pytest.mark.parametrize('pose', [(-8.8, -5.5, 0.0), (-1.0, -1.0, 0.0), (7.5, 5.8, 2.5)])
def test_the_laser_fits_the_map_only_at_the_right_place(pose):
    x, y, yaw = pose
    points = scan(pose)
    assert LOCATOR.fit(pose, points) > LOST_BELOW
    assert LOCATOR.fit((x + 0.5, y + 0.5, yaw), points) < LOST_BELOW
    assert LOCATOR.fit((x, y, yaw + 0.3), points) < LOST_BELOW


def test_the_robot_is_found_anywhere_facing_any_way():
    """Fails if two parts of the warehouse look the same."""
    for pose in random_poses(25):
        found, certain = LOCATOR.search(scan(pose))
        assert certain, pose
        assert math.dist(found[:2], pose[:2]) < 0.1, pose
        assert math.cos(found[2] - pose[2]) > 0.99, pose


def test_a_small_slip_along_an_aisle_is_measured():
    for x in (-1.0, -0.7, -0.4):
        found, _ = LOCATOR.search(scan((x, -1.0, 0.0)))
        assert found[0] == pytest.approx(x, abs=0.05)


def test_the_robot_is_not_certain_in_an_empty_square_room():
    room = {**LAYOUT, 'size': [6.0, 6.0], 'inner_walls': [], 'shelves': [], 'fixtures': []}
    points = [
        (r * math.cos(math.radians(d)), r * math.sin(math.radians(d)))
        for d in range(0, 360, 2)
        for r in [beam(1.0, 2.0, math.radians(d), on_the_map(room))]
    ]
    _, certain = Locator(room).search(points)
    assert not certain
