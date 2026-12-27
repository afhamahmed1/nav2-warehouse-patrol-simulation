"""Drive the robot around the route and record what happened."""

import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.logging import LoggingSeverity
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.mission import RETURN, run_patrol
from warehouse_patrol.picture import draw
from warehouse_patrol.results import check_for_bump, Leg, save_csv, summary
from warehouse_patrol.route import load_route


class Recorder:
    """Measures one leg at a time: distance driven, nearest obstacle and the path taken."""

    def __init__(self, navigator):
        self.position = None
        self.start_leg()
        navigator.create_subscription(Odometry, 'odom', self.on_odom, 10)
        navigator.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def start_leg(self):
        """Forget the previous leg."""
        self.metres = 0.0
        self.closest = math.inf
        self.trail = []

    def on_odom(self, message):
        """Add the distance moved since the last wheel reading."""
        point = message.pose.pose.position
        if self.position is not None:
            self.metres += math.dist(self.position, (point.x, point.y))
        self.position = (point.x, point.y)

    def on_scan(self, message):
        """Remember the shortest valid laser reading. Beams that hit nothing are infinite."""
        valid = [r for r in message.ranges if message.range_min < r < message.range_max]
        self.closest = min([self.closest, *valid])

    def add_to_trail(self, feedback):
        """Keep Nav2's estimate of where the robot is on the map."""
        if feedback:
            point = feedback.current_pose.pose.position
            self.trail.append((point.x, point.y))


def to_pose(waypoint, navigator):
    """Convert a waypoint to the message type Nav2 expects."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = waypoint.x
    pose.pose.position.y = waypoint.y
    # A rotation about the vertical axis, written as a quaternion
    pose.pose.orientation.z = math.sin(waypoint.yaw / 2)
    pose.pose.orientation.w = math.cos(waypoint.yaw / 2)
    return pose


def drive_to(navigator, waypoint, timeout, recorder):
    """Drive to one waypoint. Returns the result and the simulated seconds taken."""
    clock = navigator.get_clock()
    started = clock.now()

    def elapsed():
        return (clock.now() - started).nanoseconds / 1e9

    if not navigator.goToPose(to_pose(waypoint, navigator)):
        return 'failed', elapsed()

    timed_out = False
    while not navigator.isTaskComplete():
        recorder.add_to_trail(navigator.getFeedback())
        if not timed_out and elapsed() > timeout:
            timed_out = True
            navigator.cancelTask()

    # Checked first: the robot may arrive just as the timeout expires
    if navigator.getResult() == TaskResult.SUCCEEDED:
        return 'reached', elapsed()
    return ('timeout' if timed_out else 'failed'), elapsed()


def main():
    """Run the patrol. Exits with 1 if any waypoint was not reached safely."""
    rclpy.init()
    navigator = BasicNavigator('patrol')
    log = navigator.get_logger()

    config = Path(get_package_share_directory('warehouse_patrol'), 'config')
    route_file = navigator.declare_parameter('route', str(config / 'route.yaml')).value
    laps = navigator.declare_parameter('laps', 1).value
    results_file = navigator.declare_parameter('results', 'results/patrol.csv').value

    route = load_route(route_file)
    log.info('Waiting for Nav2 to start (about 20 seconds)')
    log.set_level(LoggingSeverity.WARN)  # this step repeats the same messages many times
    navigator.setInitialPose(to_pose(route.start, navigator))
    navigator.waitUntilNav2Active()
    log.set_level(LoggingSeverity.INFO)

    recorder = Recorder(navigator)
    trails = []

    def visit(lap, waypoint):
        if waypoint.name == RETURN:
            log.warning('Too many failures in a row. Going back to the start.')
        else:
            log.info(f'Lap {lap}: driving to {waypoint.name}')
        recorder.start_leg()
        result, seconds = drive_to(navigator, waypoint, route.timeout, recorder)
        result = check_for_bump(result, recorder.closest)
        log.info(f'Lap {lap}: {waypoint.name} {result} after {seconds:.1f} s')
        trails.append((result, recorder.trail))
        return Leg(
            lap,
            waypoint.name,
            result,
            seconds=round(seconds, 1),
            metres=round(recorder.metres, 2),
            closest=round(recorder.closest, 2),
        )

    legs = []
    try:
        for leg in run_patrol(route, laps, visit):
            legs.append(leg)
    except KeyboardInterrupt:
        pass  # still save the legs that finished

    save_csv(legs, results_file)
    picture = Path(results_file).with_suffix('.svg')
    picture.write_text(draw(load_layout(config / 'layout.yaml'), route, trails))
    print(f'{summary(legs)}. Saved to {results_file} and {picture}', flush=True)
    sys.exit(0 if legs and all(leg.result == 'reached' for leg in legs) else 1)


if __name__ == '__main__':
    main()
