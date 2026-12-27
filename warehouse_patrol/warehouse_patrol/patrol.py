"""Drive the robot around the route and record what happened."""

import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.logging import LoggingSeverity
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from warehouse_patrol.build_world import load_layout
from warehouse_patrol.mission import RETURN, run_patrol
from warehouse_patrol.navigator import Navigator
from warehouse_patrol.picture import draw
from warehouse_patrol.position import PositionWatcher, to_pose
from warehouse_patrol.results import judge, Leg, save_csv, summary
from warehouse_patrol.route import load_route
from warehouse_patrol.simulator import true_pose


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
        self.trails = [[]]  # a new one starts whenever the robot's position is corrected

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
            self.trails[-1].append((point.x, point.y))

    def add_correction(self):
        """Note that the robot was lost and has been found."""
        self.trails.append([])


def drive_once(navigator, waypoint, should_stop, recorder):
    """Send one goal to Nav2. Returns 'reached', 'failed' or 'stopped'."""
    if not navigator.goToPose(to_pose(navigator, waypoint.x, waypoint.y, waypoint.yaw)):
        return 'failed'

    stopped = False
    while not navigator.isTaskComplete():
        recorder.add_to_trail(navigator.getFeedback())
        if not stopped and should_stop():
            stopped = True
            navigator.cancelTask()

    # Checked first: the robot may arrive just as it is told to stop
    if navigator.getResult() == TaskResult.SUCCEEDED:
        return 'reached'
    return 'stopped' if stopped else 'failed'


def find_robot(navigator, recorder, watcher):
    """Correct Nav2's idea of where the robot is."""
    log = navigator.get_logger()
    log.warning('The laser does not match the map. Finding the robot.')
    metres = watcher.recover()
    if metres is None:
        log.warning('Nowhere on the map fits. Trying again.')
    else:
        log.info(f'Found it, {metres:.2f} m from where Nav2 thought')
        recorder.add_correction()


def drive_to(navigator, waypoint, lookout, timeout, recorder, watcher):
    """
    Drive to a waypoint, finding the robot again if it gets lost.

    Nav2 can only say that it thinks it arrived. If the robot may be somewhere that looks the
    same, it heads for the lookout until it is certain, then comes back.
    """
    clock = navigator.get_clock()
    started = clock.now()

    def is_late():
        return (clock.now() - started).nanoseconds / 1e9 > timeout

    def off_course():
        return is_late() or watcher.is_lost()

    while not is_late():
        if watcher.is_lost():
            find_robot(navigator, recorder, watcher)
            continue
        result = drive_once(navigator, waypoint, off_course, recorder)
        if result == 'stopped' or not watcher.knows_position():
            continue
        if result == 'failed' or watcher.certain:
            return result
        navigator.get_logger().info('Another place looks the same from here. Driving on to check.')
        drive_once(navigator, lookout, lambda: off_course() or watcher.certain, recorder)
    return 'timeout'


def main():
    """Run the patrol. Exits with 1 if any waypoint was not reached safely."""
    rclpy.init()
    navigator = Navigator('patrol')
    log = navigator.get_logger()

    config = Path(get_package_share_directory('warehouse_patrol'), 'config')
    route_file = navigator.declare_parameter('route', str(config / 'route.yaml')).value
    laps = navigator.declare_parameter('laps', 1).value
    results_file = navigator.declare_parameter('results', 'results/patrol.csv').value

    layout = load_layout(config / 'layout.yaml')
    route = load_route(route_file)
    start = route.start
    log.info('Waiting for Nav2 to start (about 20 seconds)')
    log.set_level(LoggingSeverity.WARN)  # this step repeats the same messages many times
    navigator.setInitialPose(to_pose(navigator, start.x, start.y, start.yaw))
    navigator.waitUntilNav2Active()
    log.set_level(LoggingSeverity.INFO)

    recorder = Recorder(navigator)
    watcher = PositionWatcher(navigator, layout)
    clock = navigator.get_clock()
    trails = []

    def visit(lap, waypoint):
        if waypoint.name == RETURN:
            log.warning('Too many failures in a row. Going back to the start.')
        else:
            log.info(f'Lap {lap}: driving to {waypoint.name}')
        recorder.start_leg()
        started = clock.now()
        result = drive_to(navigator, waypoint, start, route.timeout, recorder, watcher)
        seconds = (clock.now() - started).nanoseconds / 1e9
        x, y, _ = true_pose()
        off_by = math.dist((x, y), (waypoint.x, waypoint.y))
        result = judge(result, recorder.closest, off_by)
        log.info(f'Lap {lap}: {waypoint.name} {result} after {seconds:.1f} s')
        trails.extend((result, trail) for trail in recorder.trails)
        return Leg(
            lap,
            waypoint.name,
            result,
            seconds=round(seconds, 1),
            metres=round(recorder.metres, 2),
            closest=round(recorder.closest, 2),
            off_by=round(off_by, 2),
            corrections=len(recorder.trails) - 1,
        )

    legs = []
    try:
        for leg in run_patrol(route, laps, visit):
            legs.append(leg)
    except KeyboardInterrupt:
        pass  # still save the legs that finished

    save_csv(legs, results_file)
    picture = Path(results_file).with_suffix('.svg')
    picture.write_text(draw(layout, route, trails))
    print(f'{summary(legs)}. Saved to {results_file} and {picture}', flush=True)
    sys.exit(0 if legs and all(leg.result == 'reached' for leg in legs) else 1)


if __name__ == '__main__':
    main()
