"""Drive the simulated forklift and worker back and forth, stopping if the robot is in the way."""

import sys

from gz.msgs10.double_pb2 import Double
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.simulator import Simulator
from warehouse_patrol.track import Track


class Traffic(Node):
    """Tells Gazebo how far along its track each thing should be."""

    def __init__(self, layout):
        super().__init__('traffic')
        self.tracks = {mover['name']: Track(mover) for mover in layout['movers']}
        self.accidents = {accident['name']: accident for accident in layout['accidents']}
        self.last_time = None
        # Like a real safety sensor, this sees where the robot is, not where it thinks it is
        self.simulator = Simulator()
        self.publishers_by_name = {
            name: self.simulator.node.advertise(f'/{name}/position', Double)
            for name in self.tracks
        }
        self.create_subscription(String, 'accidents', self.on_accident, 10)
        self.create_timer(0.1, self.move)

    def on_accident(self, message):
        """Stop whatever has broken down."""
        accident = self.accidents[message.data]
        if 'stops' in accident:
            self.tracks[accident['stops']].break_down(accident['seconds'])

    def move(self):
        """Take one small step along each track."""
        now = self.get_clock().now()
        if self.last_time is not None:
            seconds = (now - self.last_time).nanoseconds / 1e9
            for name, track in self.tracks.items():
                distance = track.step(seconds, self.simulator.robot)
                self.publishers_by_name[name].publish(Double(data=distance))
        self.last_time = now


def main():
    """Run until the simulation stops."""
    rclpy.init()
    try:
        rclpy.spin(Traffic(load_layout(sys.argv[1])))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
