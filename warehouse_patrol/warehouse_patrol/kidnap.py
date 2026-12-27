"""Test the robot by picking it up and putting it down somewhere else, again and again."""

import math
from pathlib import Path
import random

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import move_robot, pick_spot, true_pose

EVERY = 40.0  # simulated seconds


class Kidnapper(Node):
    """Moves the robot every so often, starting from when it first drives."""

    def __init__(self, layout):
        super().__init__('kidnapper')
        self.layout = layout
        self.chance = random.Random(1)  # the same moves every time
        self.timer = None
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, message):
        """Start the clock once the robot is driving."""
        if self.timer is None and message.twist.twist.linear.x > 0.1:
            self.timer = self.create_timer(EVERY, self.kidnap)

    def kidnap(self):
        """Move the robot once."""
        before = true_pose()
        after = pick_spot(self.layout, before, self.chance)
        move_robot(*after)
        self.get_logger().info(f'Moved the robot {math.dist(before[:2], after[:2]):.1f} m')


def main():
    """Run until stopped."""
    rclpy.init()
    config = Path(get_package_share_directory('warehouse_patrol'), 'config')
    try:
        rclpy.spin(Kidnapper(load_layout(config / 'layout.yaml')))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
