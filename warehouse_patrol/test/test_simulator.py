import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from gz.msgs10.pose_v_pb2 import Pose_V
import pytest
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import FALLING_BOX, is_clear, pick_spot, ROBOT, Simulator

LAYOUT = load_layout(Path(__file__).parents[1] / 'config' / 'layout.yaml')


def test_reads_the_robots_position_from_gazebo():
    message = Pose_V()
    message.pose.add(name='forklift').position.x = 5.0
    robot = message.pose.add(name=ROBOT)
    robot.position.x, robot.position.y = -3.0, 0.5
    robot.orientation.z, robot.orientation.w = math.sin(0.6), math.cos(0.6)
    simulator = Simulator()
    simulator.on_poses(message)
    assert simulator.true_pose() == pytest.approx((-3.0, 0.5, 1.2))


def test_falling_boxes_are_valid():
    for accident in LAYOUT['accidents']:
        for box in accident.get('boxes', []):
            model = ET.fromstring(FALLING_BOX.format(name='box', z=1.0, **box))
            assert model.find('.//collision//size').text.split()[0] == str(box['length'])


def test_the_robot_is_put_down_somewhere_clear():
    assert is_clear(LAYOUT, -1.0, -1.0)
    assert not is_clear(LAYOUT, -1.0, 0.0)  # in a shelf
    assert not is_clear(LAYOUT, -7.3, 1.0)  # on the forklift's track
    assert not is_clear(LAYOUT, 1.5, -3.0)  # where a shelf collapses
    assert not is_clear(LAYOUT, 12.0, 0.0)  # outside

    pose = (5.0, -5.5, 0.0)
    for seed in range(50):
        x, y, yaw = pick_spot(LAYOUT, pose, random.Random(seed), 0.3, 1.0, 0.5)
        assert is_clear(LAYOUT, x, y)
        assert 0.3 <= math.dist((x, y), pose[:2]) <= 1.2
        assert abs(yaw) <= 0.5


def test_a_spot_is_found_even_if_there_is_no_room_nearby():
    pose = (1.0, -3.0, 0.0)  # between a dropped box and where a shelf collapses
    x, y, _ = pick_spot(LAYOUT, pose, random.Random(1), 0.3, 1.0, 0.5)
    assert math.dist((x, y), pose[:2]) > 1.0
