"""
Work out where the robot is by comparing its laser readings with the map.

Plain Python, no ROS. A pose is (x, y, yaw). Laser points are (x, y) pairs measured
from the robot, with x pointing forwards.
"""

import math

import numpy as np
from warehouse_patrol.build_world import on_the_map

CELL = 0.025  # metres per square in the table of distances
EDGE = 1.0  # metres the table covers outside the floor
NEAR = 0.15  # a laser point this close to a mapped surface fits the map, in metres

# The robot may be lost if a smaller share of the points than this fits. In 3,000 scans recorded
# in simulation, at least 0.77 fitted when Nav2 was right, and at most 0.35 when it was wrong.
LOST_BELOW = 0.6

# Another place is a rival if it is at least this far away and scores almost as well
APART = 0.7  # metres
ALMOST = 0.05

KEPT = 200  # how many of the most promising places a search looks at closely


class Locator:
    """Compares laser points with the walls, shelves and fixtures on the map."""

    def __init__(self, layout):
        self.size = np.array(layout['size'])
        boxes = on_the_map(layout)
        self.centres = np.array([(b['x'], b['y']) for b in boxes])
        self.halves = np.array([(b['length'] / 2, b['width'] / 2) for b in boxes])
        # Work out how far every place is from a mapped surface once, because the search
        # needs that millions of times
        self.corner = -self.size / 2 - EDGE
        x, y = (np.arange(start, -start, CELL) for start in self.corner)
        places = np.stack(np.meshgrid(x, y, indexing='ij'), axis=-1)
        self.table = np.full(places.shape[:2], np.inf, dtype=np.float32)
        for centre, half in zip(self.centres, self.halves):
            gap = np.abs(places - centre) - half
            outside = np.hypot(*np.moveaxis(np.maximum(gap, 0), -1, 0))
            inside = np.minimum(gap.max(axis=-1), 0)
            np.minimum(self.table, np.abs(outside + inside), out=self.table)
        self.floor = self.places_to_try()

    def places_to_try(self):
        """Return poses all over the floor, leaving out those inside something."""
        length, width = self.size / 2 - 0.2
        poses = np.stack(np.meshgrid(
            np.arange(-length, length, 0.25),
            np.arange(-width, width, 0.25),
            np.arange(0, 2 * math.pi, math.radians(7.5)),
        ), axis=-1).reshape(-1, 3).astype(np.float32)
        for centre, half in zip(self.centres, self.halves):
            poses = poses[(np.abs(poses[:, :2] - centre) > half + 0.1).any(axis=1)]
        return poses

    def look_up(self, x, y):
        """Read distances from the table. Places outside it get the nearest edge."""
        column = np.rint((x - self.corner[0]) / CELL).astype(np.int32)
        row = np.rint((y - self.corner[1]) / CELL).astype(np.int32)
        columns, rows = self.table.shape
        return self.table[column.clip(0, columns - 1), row.clip(0, rows - 1)]

    def compare(self, poses, points):
        """Return the share of points that fit, and their average distance from the map."""
        x, y, yaw = (column[:, None] for column in np.atleast_2d(poses).T.astype(np.float32))
        ahead, left = np.asarray(points, dtype=np.float32).T
        distance = self.look_up(
            x + ahead * np.cos(yaw) - left * np.sin(yaw),
            y + ahead * np.sin(yaw) + left * np.cos(yaw),
        )
        # Points on things that are not on the map can be far off. Do not let them dominate.
        return (distance < NEAR).mean(axis=1), np.minimum(distance, 0.5).mean(axis=1)

    def fit(self, pose, points):
        """Return the share of laser points that match the map if the robot is at this pose."""
        return float(self.compare(pose, points)[0][0])

    def blocked(self, poses, points):
        """
        Return the share of beams that would have to pass through something on the map.

        Things that are not on the map can stop a beam early, but nothing lets it through a wall.
        """
        ahead, left = np.asarray(points).T
        reach = np.hypot(ahead, left)
        angle = poses[:, 2:] + np.arctan2(left, ahead)
        nearest = np.full(angle.shape, np.inf)
        steps = [np.where(np.abs(s) < 1e-9, 1e-9, s) for s in (np.cos(angle), np.sin(angle))]
        for centre, half in zip(self.centres, self.halves):
            enter, leave = 0.0, np.inf
            for axis, step in enumerate(steps):
                size = max(half[axis] - 0.1, 0.001)  # brushing past a corner is fine
                one = (centre[axis] - size - poses[:, axis:axis + 1]) / step
                two = (centre[axis] + size - poses[:, axis:axis + 1]) / step
                enter = np.maximum(enter, np.minimum(one, two))
                leave = np.minimum(leave, np.maximum(one, two))
            nearest = np.where(enter < leave, np.minimum(nearest, enter), nearest)
        return (nearest < reach - 0.2).mean(axis=1)

    def search(self, points):
        """
        Return the pose where the laser points fit the map best, and whether that is certain.

        It is not certain if somewhere else fits almost as well.
        """
        points = np.asarray(points)

        # Try the whole floor roughly, with a few of the points
        few = points[::max(len(points) // 40, 1)]
        distance = np.concatenate([
            self.compare(part, few)[1] for part in np.array_split(self.floor, 10)
        ])
        poses = self.floor[np.argsort(distance)[:KEPT]]

        # Improve the most promising ones in smaller and smaller steps
        step = np.array([0.125, 0.125, math.radians(3.75)])
        nudges = np.stack(np.meshgrid(*[[-1, 0, 1]] * 3), axis=-1).reshape(-1, 3)
        for _ in range(5):
            options = poses[:, None] + nudges * step
            fit, distance = self.compare(options.reshape(-1, 3), points[::2])
            best = (fit - distance).reshape(len(poses), -1).argmax(axis=1)
            poses = options[np.arange(len(poses)), best]
            step = step / 2

        fit, distance = self.compare(poses, points)
        score = fit - distance - self.blocked(poses, points)
        best = score.argmax()
        away = np.hypot(*(poses[:, :2] - poses[best, :2]).T)
        turned = np.cos(poses[:, 2] - poses[best, 2]) < 0.7
        rivals = ((away > APART) | turned) & (score > score[best] - ALMOST)
        return tuple(float(value) for value in poses[best]), not rivals.any()
