"""Drive the simulated forklift back and forth, stopping if the robot is in its way."""

import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.track import Track


class Forklift(Node):
    """Tells Gazebo where on its track the forklift should be."""

    def __init__(self, layout_file):
        super().__init__('forklift')
        self.track = Track(load_layout(layout_file)['forklift'])
        self.last_time = None
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.publisher = self.create_publisher(Float64, 'forklift/position', 1)
        self.create_timer(0.1, self.move)

    def find_robot(self):
        """Return the robot's (x, y) on the map, or None if Nav2 has not placed it yet."""
        try:
            found = self.transforms.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        return found.transform.translation.x, found.transform.translation.y

    def move(self):
        """Take one small step along the track."""
        now = self.get_clock().now()
        if self.last_time is not None:
            seconds = (now - self.last_time).nanoseconds / 1e9
            y = self.track.step(seconds, self.find_robot())
            self.publisher.publish(Float64(data=y - self.track.forklift['y_min']))
        self.last_time = now


def main():
    """Run until the simulation stops."""
    rclpy.init()
    try:
        rclpy.spin(Forklift(sys.argv[1]))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
