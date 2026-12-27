"""Drive the simulated forklift back and forth, stopping if the robot is in its way."""

import sys

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import ROBOT
from warehouse_patrol.track import Track


class Forklift(Node):
    """Tells Gazebo where on its track the forklift should be."""

    def __init__(self, layout_file):
        super().__init__('forklift')
        self.track = Track(load_layout(layout_file)['forklift'])
        self.last_time = None
        # Like a real safety sensor, this sees where the robot is, not where it thinks it is
        self.robot = None
        self.gazebo = GazeboNode()
        self.gazebo.subscribe(Pose_V, '/world/warehouse/dynamic_pose/info', self.on_poses)
        self.publisher = self.create_publisher(Float64, 'forklift/position', 1)
        self.create_timer(0.1, self.move)

    def on_poses(self, message):
        """Remember the robot's (x, y)."""
        for model in message.pose:
            if model.name == ROBOT:
                self.robot = model.position.x, model.position.y

    def move(self):
        """Take one small step along the track."""
        now = self.get_clock().now()
        if self.last_time is not None:
            seconds = (now - self.last_time).nanoseconds / 1e9
            y = self.track.step(seconds, self.robot)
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
