"""Notice when the robot is not where Nav2 thinks it is, and put that right."""

import math

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from warehouse_patrol.locate import Locator, LOST_BELOW

# Simulated seconds
CHECK_EVERY = 2.0  # how often to search the whole map, even if nothing looks wrong
SETTLE = 1.0  # how long to stand still before looking around
PATIENCE = 5.0  # how long to wait for the laser before carrying on without it

# Nav2 is wrong if the laser puts the robot further away than this
METRES_OFF, RADIANS_OFF = 0.3, 0.35


def to_pose(navigator, x, y, yaw):
    """Make the message type Nav2 expects for a place on the map."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    # A rotation about the vertical axis, written as a quaternion
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def difference(one, two):
    """Return how far apart two poses are, in metres and in radians."""
    turned = abs((one[2] - two[2] + math.pi) % (2 * math.pi) - math.pi)
    return math.dist(one[:2], two[:2]), turned


def agree(one, two):
    """Return whether two poses are close enough to be the same place."""
    metres, radians = difference(one, two)
    return metres < METRES_OFF and radians < RADIANS_OFF


class PositionWatcher:
    """
    Checks Nav2's idea of where the robot is, using only the laser and the map.

    Nav2 follows the robot from place to place, so once it is wrong it can stay wrong. This
    looks at the whole map afresh, every 2 seconds or as soon as a scan does not fit.
    """

    def __init__(self, navigator, layout):
        self.navigator = navigator
        self.locator = Locator(layout)
        self.scan = None
        self.checks = 0
        self.next_check = 0.0  # scans from this time on can be used for the next check
        self.proven = False  # whether the last check showed that Nav2 is right
        self.wrong = 0  # how many checks in a row showed that Nav2 is wrong
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, navigator)
        navigator.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )

    def find(self, frame, seen_from, time):
        """Return the x, y and yaw of one part of the robot or map, seen from another."""
        found = self.transforms.lookup_transform(seen_from, frame, time).transform
        yaw = 2 * math.atan2(found.rotation.z, found.rotation.w)
        return found.translation.x, found.translation.y, yaw

    def laser_points(self, scan):
        """Return where each beam ended, measured from the robot. Skips beams that hit nothing."""
        x, y, yaw = self.find(scan.header.frame_id, 'base_footprint', Time())
        return [
            (x + r * math.cos(yaw + angle), y + r * math.sin(yaw + angle))
            for angle, r in (
                (scan.angle_min + i * scan.angle_increment, r) for i, r in enumerate(scan.ranges)
            )
            if scan.range_min < r < scan.range_max
        ]

    def on_scan(self, message):
        """Check the scan before this one, because Nav2 now knows where the robot was then."""
        scan, self.scan = self.scan, message
        if scan is None:
            return
        time = Time.from_msg(scan.header.stamp)
        seconds = time.nanoseconds / 1e9
        try:
            pose = self.find('base_footprint', 'map', time)
            points = self.laser_points(scan)
        except TransformException:
            return  # Nav2 is still starting
        if not points:
            return
        if seconds < self.next_check and self.locator.fit(pose, points) > LOST_BELOW:
            return
        found, certain = self.locator.search(points)
        self.checks += 1
        self.proven = certain and agree(found, pose)
        self.wrong = self.wrong + 1 if certain and not self.proven else 0
        # Repeat a check that finds something wrong straight away
        self.next_check = seconds + (0 if self.wrong else CHECK_EVERY)

    def is_lost(self):
        """Return whether Nav2 is wrong. One check is not enough, as the robot may be turning."""
        return self.wrong > 1

    def wait_until(self, done):
        """Keep listening to the laser until something is true, but not forever."""
        clock = self.navigator.get_clock()
        started = clock.now()
        while not done() and (clock.now() - started).nanoseconds / 1e9 < PATIENCE:
            rclpy.spin_once(self.navigator, timeout_sec=0.1)

    def pause(self):
        """Give whatever is wrong a chance to pass."""
        self.wait_until(lambda: False)

    def check_now(self):
        """Use the next scan for a check, instead of waiting for CHECK_EVERY."""
        self.proven = False
        self.next_check = self.navigator.get_clock().now().nanoseconds / 1e9

    def confirm(self):
        """Check again now. Returns whether the robot is certainly where Nav2 thinks it is."""
        self.check_now()
        before = self.checks
        self.wait_until(lambda: self.proven or self.checks > before + 1)
        # The search takes a moment, so look once more in case something moved the robot meanwhile
        last = self.scan
        self.wait_until(lambda: self.scan is not last)
        return self.proven

    def recover(self):
        """
        Find the robot on the map and tell Nav2. The robot must have stopped driving.

        Returns how far Nav2 was wrong, in metres and in radians, or None if the robot could be in
        two places.
        """
        clock = self.navigator.get_clock()
        started = clock.now()
        self.wait_until(lambda: (clock.now() - started).nanoseconds / 1e9 > SETTLE)
        guess = self.find('base_footprint', 'map', Time())
        pose, certain = self.locator.search(self.laser_points(self.scan))
        self.wrong = 0
        if not certain:
            return None  # drive on, and look again from somewhere else
        self.navigator.setInitialPose(to_pose(self.navigator, *pose))
        self.check_now()
        self.wait_until(lambda: self.proven)  # gives Nav2 time to use it
        self.wrong = 0
        self.navigator.clearAllCostmaps()  # obstacles were remembered in the wrong places
        return difference(guess, pose)
