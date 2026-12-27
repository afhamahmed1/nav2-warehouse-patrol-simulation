"""
Ask the simulator where the robot really is, or move it.

The robot itself never uses this. It is only for checking results and for testing.
"""

import math
import re
import subprocess

ROBOT = 'turtlebot3_waffle'

# Used when moving the robot, in metres
NEAREST, FURTHEST = 1.0, 3.0
ROOM = 0.45  # space to leave around it


def parse_pose(text):
    """Read x, y and yaw from what 'gz model --pose' prints."""
    rows = re.findall(r'\[(\S+) (\S+) (\S+)\]', text)
    (x, y, _), (_, _, yaw) = rows[-2:]
    return float(x), float(y), float(yaw)


def true_pose():
    """Return the robot's real x, y and yaw."""
    command = ['gz', 'model', '-m', ROBOT, '--pose']
    return parse_pose(subprocess.run(command, capture_output=True, text=True, timeout=20).stdout)


def move_robot(x, y, yaw):
    """Pick the robot up and put it down somewhere else. Its wheels do not notice."""
    request = (
        f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.02}}, '
        f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'
    )
    subprocess.run([
        'gz', 'service', '-s', '/world/warehouse/set_pose', '--reqtype', 'gz.msgs.Pose',
        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request,
    ], check=True, capture_output=True, timeout=20)


def is_clear(layout, x, y):
    """Return whether there is room for the robot here, away from the forklift's track."""
    lift = layout['forklift']
    track = {
        'x': lift['x'],
        'y': (lift['y_min'] + lift['y_max']) / 2,
        'length': lift['length'],
        'width': lift['y_max'] - lift['y_min'] + lift['width'],
    }
    length, width = layout['size']
    if abs(x) > length / 2 - ROOM or abs(y) > width / 2 - ROOM:
        return False
    return not any(
        abs(x - box['x']) < box['length'] / 2 + ROOM
        and abs(y - box['y']) < box['width'] / 2 + ROOM
        for box in [*layout['shelves'], *layout['surprise_obstacles'], track]
    )


def pick_spot(layout, pose, chance):
    """Return a clear spot 1 to 3 m away, facing up to a quarter turn either way."""
    x, y, yaw = pose
    while True:
        metres = chance.uniform(NEAREST, FURTHEST)
        direction = chance.uniform(-math.pi, math.pi)
        spot = x + metres * math.cos(direction), y + metres * math.sin(direction)
        if is_clear(layout, *spot):
            return *spot, yaw + chance.uniform(-math.pi / 2, math.pi / 2)
