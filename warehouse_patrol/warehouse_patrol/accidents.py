"""Make things go wrong during a patrol, at times the robot cannot predict."""

import math
from pathlib import Path
import random

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import pick_spot, Simulator

GAP = 15.0, 35.0  # shortest and longest wait before the next accident, in simulated seconds
KEEP_AWAY = 1.5  # nothing falls this close to the robot, in metres
KNOCK = 0.3, 1.0, math.radians(60)  # least and most metres it is pushed, and how far it turns


class Accidents(Node):
    """Goes through the accidents in layout.yaml in a random order, again and again."""

    def __init__(self, layout):
        super().__init__('accidents')
        seed = self.declare_parameter('seed', 0).value or random.randrange(1, 10000)
        self.get_logger().info(f'Accidents are on. Add seed:={seed} to get the same ones again.')
        self.layout = layout
        self.chance = random.Random(seed)
        self.simulator = Simulator()
        self.waiting = []
        self.under_way = []  # (accident, when it ends)
        self.next = None  # when the next one happens
        self.publisher = self.create_publisher(String, 'accidents', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(0.5, self.tick)

    def now(self):
        """Return the simulated time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def on_odom(self, message):
        """Start the clock once the robot is driving."""
        if self.next is None and message.twist.twist.linear.x > 0.1:
            self.next = self.now() + self.chance.uniform(*GAP)

    def tick(self):
        """Clear up old accidents and cause new ones."""
        now = self.now()
        for accident, end in list(self.under_way):
            if now > end:
                self.clear_up(accident)
                self.under_way.remove((accident, end))
        if self.next is None or now < self.next:
            return
        if not self.waiting:
            self.waiting = list(self.layout['accidents'])
            self.chance.shuffle(self.waiting)
        for accident in self.waiting:
            if self.is_possible(accident):
                self.cause(accident)
                self.waiting.remove(accident)
                self.under_way.append((accident, now + accident['seconds']))
                self.next = now + self.chance.uniform(*GAP)
                return

    def is_possible(self, accident):
        """Return False if something would land on the robot, or has not been cleared up yet."""
        if any(accident is other for other, _ in self.under_way):
            return False
        robot = self.simulator.true_pose()[:2]
        return all(
            math.dist(robot, (box['x'], box['y'])) > KEEP_AWAY
            for box in accident.get('boxes', [])
        )

    def cause(self, accident):
        """Make it happen, and tell the other programs so they can react or record it."""
        name = accident['name']
        self.get_logger().warning(f'Accident: {name}')
        for i, box in enumerate(accident.get('boxes', [])):
            self.simulator.drop(f'{name}_{i}', box)
        if name == 'laser_fails':
            self.simulator.blind(accident['seconds'])
        if name == 'robot_is_knocked':
            self.simulator.move_robot(
                *pick_spot(self.layout, self.simulator.robot, self.chance, *KNOCK)
            )
        self.publisher.publish(String(data=name))

    def clear_up(self, accident):
        """Put things back to normal."""
        name = accident['name']
        for i, _ in enumerate(accident.get('boxes', [])):
            self.simulator.remove(f'{name}_{i}')
        self.get_logger().info(f'Over: {name}')


def main():
    """Run until stopped."""
    rclpy.init()
    config = Path(get_package_share_directory('warehouse_patrol'), 'config')
    try:
        rclpy.spin(Accidents(load_layout(config / 'layout.yaml')))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
