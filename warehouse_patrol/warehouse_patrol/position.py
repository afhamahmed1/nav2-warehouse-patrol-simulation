"""Notice when the robot is not where Nav2 thinks it is, and put that right."""

from collections import deque
import math

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from warehouse_patrol.locate import Locator, LOST_BELOW

# Simulated seconds
PATIENCE = 2.0  # how long the laser must disagree with the map before the robot counts as lost
SETTLE = 1.0  # how long to stand still before looking around
RECHECK = 1.0  # how often to look for proof of where the robot is, when that is uncertain

# Something may have moved the robot if Nav2's position slides this many metres further than
# the wheels turned, within PATIENCE. Normal driving stayed under 0.15 in simulation.
JUMP = 0.25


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


def place(pose, x, y):
    """Convert a point measured from a pose to the frame that the pose is in."""
    left, up, yaw = pose
    return (
        left + x * math.cos(yaw) - y * math.sin(yaw),
        up + x * math.sin(yaw) + y * math.cos(yaw),
    )


class PositionWatcher:
    """
    Compares every laser scan with the map.

    The robot is lost when they disagree. It is uncertain when they agree, but it may be
    somewhere else that looks the same, like the other aisle.
    """

    def __init__(self, navigator, layout):
        self.navigator = navigator
        self.locator = Locator(layout)
        self.scan = None
        self.checked = self.last_good = 0.0  # when a scan was last compared, and last fitted
        self.certain = True  # the patrol starts from a known place
        self.searched = 0.0  # when the last search for proof was
        self.wheels = deque()  # where the wheels started from on the map, lately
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
        laser = self.find(scan.header.frame_id, 'base_footprint', Time())
        return [
            place(laser, r * math.cos(angle), r * math.sin(angle))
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
        try:
            pose = self.find('base_footprint', 'map', time)
            driven = self.find('base_footprint', 'odom', time)
            wheels = self.find('odom', 'map', time)
            points = self.laser_points(scan)
        except TransformException:
            return  # Nav2 is still starting
        first = self.checked == 0.0
        self.checked = time.nanoseconds / 1e9
        if first or (points and self.locator.fit(pose, points) >= LOST_BELOW):
            self.last_good = self.checked
        else:
            self.certain = False  # this never happened in normal driving, even for one scan

        self.wheels.append((self.checked, wheels))
        while self.wheels[0][0] < self.checked - PATIENCE:
            self.wheels.popleft()
        expected = place(self.wheels[0][1], *driven[:2])
        if math.dist(expected, pose[:2]) > JUMP:
            self.certain = False
        if not self.certain and points and self.checked > self.searched + RECHECK:
            self.searched = self.checked
            found, only_one = self.locator.search(pose, points)
            self.certain = only_one and math.dist(found[:2], pose[:2]) < JUMP

    def is_lost(self):
        """Return whether the laser has disagreed with the map for a while."""
        return self.checked - self.last_good > PATIENCE

    def knows_position(self):
        """Return whether a new scan fits the map, waiting a moment for one that does."""
        started = self.checked
        while self.last_good <= started and self.checked < started + PATIENCE:
            rclpy.spin_once(self.navigator, timeout_sec=0.1)
        return self.last_good > started

    def recover(self):
        """
        Find the robot on the map and tell Nav2. The robot must have stopped driving.

        Returns how far Nav2 was wrong, in metres, or None if nowhere fits.
        """
        started = self.checked
        while self.checked < started + SETTLE:
            rclpy.spin_once(self.navigator, timeout_sec=0.1)
        guess = self.find('base_footprint', 'map', Time())
        points = self.laser_points(self.scan)
        pose, certain = self.locator.search(guess, points)
        if self.locator.fit(pose, points) < LOST_BELOW:
            self.last_good = self.checked  # drive on, and look again from somewhere else
            return None
        self.navigator.setInitialPose(to_pose(self.navigator, *pose))
        self.knows_position()  # gives Nav2 time to use it
        self.wheels.clear()  # this jump was on purpose
        self.certain = certain
        self.navigator.clearAllCostmaps()  # obstacles were remembered in the wrong places
        return math.dist(guess[:2], pose[:2])
