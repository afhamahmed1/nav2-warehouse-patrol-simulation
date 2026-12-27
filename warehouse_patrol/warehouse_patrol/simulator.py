"""
Ask the simulator where the robot really is, or change something in it.

The robot itself never uses this. It is only for checking results and for causing trouble.
"""

import math
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

ROBOT = 'turtlebot3_waffle'
WORLD = '/world/warehouse'
REPLY_WITHIN = 5000  # milliseconds

ROOM = 0.45  # metres to leave around the robot when moving it
DROP = 0.6  # metres that boxes fall
SCANS_PER_SECOND = 5.0

FALLING_BOX = """<sdf version="1.9">
  <model name="{name}">
    <pose>{x} {y} {z} 0 0 0</pose>
    <link name="link">
      <inertial>
        <mass>50</mass>
        <inertia><ixx>3</ixx><iyy>3</iyy><izz>3</izz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{length} {width} {height}</size></box></geometry>
        <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class Simulator:
    """A connection to Gazebo."""

    def __init__(self):
        self.node = Node()
        self.robot = None  # its real x, y and yaw
        self.node.subscribe(Pose_V, f'{WORLD}/dynamic_pose/info', self.on_poses)

    def on_poses(self, message):
        """Remember where the robot is."""
        for model in message.pose:
            if model.name == ROBOT:
                turn = model.orientation
                yaw = 2 * math.atan2(turn.z, turn.w)
                self.robot = model.position.x, model.position.y, yaw

    def true_pose(self):
        """Return the robot's real x, y and yaw, waiting for the first message."""
        while self.robot is None:
            time.sleep(0.05)
        return self.robot

    def ask(self, service, request):
        """Tell Gazebo to change something in the world."""
        done, answer = self.node.request(
            f'{WORLD}/{service}', request, type(request), Boolean, REPLY_WITHIN
        )
        if not done or not answer.data:
            raise RuntimeError(f'Gazebo did not do {service}')

    def move_robot(self, x, y, yaw):
        """Pick the robot up and put it down somewhere else. Its wheels do not notice."""
        pose = Pose(name=ROBOT)
        pose.position.x, pose.position.y, pose.position.z = x, y, 0.02
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.ask('set_pose', pose)

    def drop(self, name, box):
        """Add a box that falls to the floor."""
        text = FALLING_BOX.format(name=name, z=box['height'] / 2 + DROP, **box)
        self.ask('create', EntityFactory(sdf=text))

    def remove(self, name):
        """Take something away."""
        self.ask('remove', Entity(name=name, type=Entity.MODEL))

    def blind(self, seconds):
        """Stop the robot's laser for a while."""
        # Gazebo decides when the next scan is as soon as one is done. So slow it down for just
        # long enough to put the next one off. This service never replies, so do not wait long.
        for rate in (1 / seconds, SCANS_PER_SECOND):
            self.node.request('/scan/set_rate', Double(data=rate), Double, Empty, 1000)


def is_clear(layout, x, y):
    """Return whether there is room for the robot here, now and if an accident happens."""
    length, width = layout['size']
    if abs(x) > length / 2 - ROOM or abs(y) > width / 2 - ROOM:
        return False
    tracks = [
        {
            'x': (mover['from'][0] + mover['to'][0]) / 2,
            'y': (mover['from'][1] + mover['to'][1]) / 2,
            'length': abs(mover['from'][0] - mover['to'][0]) + mover['length'],
            'width': abs(mover['from'][1] - mover['to'][1]) + mover['width'],
        }
        for mover in layout['movers']
    ]
    fallen = [box for accident in layout['accidents'] for box in accident.get('boxes', [])]
    return not any(
        abs(x - box['x']) < box['length'] / 2 + ROOM
        and abs(y - box['y']) < box['width'] / 2 + ROOM
        for box in [
            *layout['inner_walls'], *layout['shelves'], *layout['fixtures'],
            *layout['surprise_obstacles'], *tracks, *fallen,
        ]
    )


def pick_spot(layout, pose, chance, nearest, furthest, turn):
    """
    Return a clear spot this far away in metres, turned by up to this many radians.

    Looks a little further each time, in case there is no room nearby.
    """
    x, y, yaw = pose
    while True:
        metres = chance.uniform(nearest, furthest)
        direction = chance.uniform(-math.pi, math.pi)
        spot = x + metres * math.cos(direction), y + metres * math.sin(direction)
        if is_clear(layout, *spot):
            return *spot, yaw + chance.uniform(-turn, turn)
        furthest *= 1.02
