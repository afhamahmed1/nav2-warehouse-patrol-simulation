"""Drive the robot around the route and record what happened."""

import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.logging import LoggingSeverity
from warehouse_patrol.results import Leg, save_csv, summary
from warehouse_patrol.route import load_route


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


def visit(navigator, waypoint, timeout):
    """Drive to one waypoint. Returns the result and the simulated seconds taken."""
    clock = navigator.get_clock()
    started = clock.now()

    def elapsed():
        return (clock.now() - started).nanoseconds / 1e9

    if not navigator.goToPose(to_pose(waypoint, navigator)):
        return 'failed', elapsed()

    timed_out = False
    while not navigator.isTaskComplete():
        if not timed_out and elapsed() > timeout:
            timed_out = True
            navigator.cancelTask()

    # Checked first: the robot may arrive just as the timeout expires
    if navigator.getResult() == TaskResult.SUCCEEDED:
        return 'reached', elapsed()
    return ('timeout' if timed_out else 'failed'), elapsed()


def main():
    """Run the patrol. Exits with 1 if any waypoint was not reached."""
    rclpy.init()
    navigator = BasicNavigator('patrol')
    log = navigator.get_logger()

    default_route = Path(get_package_share_directory('warehouse_patrol'), 'config', 'route.yaml')
    route_file = navigator.declare_parameter('route', str(default_route)).value
    laps = navigator.declare_parameter('laps', 1).value
    results_file = navigator.declare_parameter('results', 'results/patrol.csv').value

    route = load_route(route_file)
    log.info('Waiting for Nav2 to start (about 20 seconds)')
    log.set_level(LoggingSeverity.WARN)  # this step repeats the same messages many times
    navigator.setInitialPose(to_pose(route.start, navigator))
    navigator.waitUntilNav2Active()
    log.set_level(LoggingSeverity.INFO)

    legs = []
    try:
        for lap in range(1, laps + 1):
            for waypoint in route.waypoints:
                log.info(f'Lap {lap}: driving to {waypoint.name}')
                result, seconds = visit(navigator, waypoint, route.timeout)
                legs.append(Leg(lap, waypoint.name, result, round(seconds, 1)))
                log.info(f'Lap {lap}: {waypoint.name} {result} after {seconds:.1f} s')
    except KeyboardInterrupt:
        pass  # still save the legs that finished

    save_csv(legs, results_file)
    print(f'{summary(legs)}. Saved to {results_file}', flush=True)
    sys.exit(0 if legs and all(leg.result == 'reached' for leg in legs) else 1)


if __name__ == '__main__':
    main()
