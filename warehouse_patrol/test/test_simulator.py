import math
from pathlib import Path
import random

from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import FURTHEST, is_clear, NEAREST, parse_pose, pick_spot

LAYOUT = load_layout(Path(__file__).parents[1] / 'config' / 'layout.yaml')

GAZEBO_SAYS = """Requesting state for world [warehouse]...

Model: [51]
  - Name: turtlebot3_waffle
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
      [-3.067480 -0.629959 0.010007]
      [0.000001 -0.000020 1.570000]
"""


def test_reads_the_position_from_gazebo():
    assert parse_pose(GAZEBO_SAYS) == (-3.06748, -0.629959, 1.57)


def test_the_robot_is_put_down_somewhere_clear():
    assert is_clear(LAYOUT, 0.0, -1.0)
    assert not is_clear(LAYOUT, 0.0, 0.0)  # in a shelf
    assert not is_clear(LAYOUT, -3.6, 1.0)  # on the forklift's track
    assert not is_clear(LAYOUT, 9.0, 0.0)  # outside

    pose = (3.8, -3.0, 0.0)
    for seed in range(50):
        x, y, _ = pick_spot(LAYOUT, pose, random.Random(seed))
        assert is_clear(LAYOUT, x, y)
        assert NEAREST <= math.dist((x, y), pose[:2]) <= FURTHEST
