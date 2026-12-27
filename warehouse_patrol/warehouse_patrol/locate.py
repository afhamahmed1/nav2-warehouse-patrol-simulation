"""
Check where the robot is by comparing its laser readings with the map.

Plain Python, no ROS. A pose is (x, y, yaw). Laser points are (x, y) pairs measured
from the robot, with x pointing forwards.
"""

import math

import numpy as np
from warehouse_patrol.build_world import make_walls

CELL = 0.025  # metres per square in the table of distances
EDGE = 1.0  # metres the table covers outside the floor
NEAR = 0.15  # a laser point this close to a mapped surface fits the map, in metres

# The robot may be lost if a smaller share of the points than this fits. Chosen from 7,000
# scans recorded in simulation: it caught every one taken more than 0.5 m from where Nav2
# thought the robot was, and 1 in 1,000 of those taken less than 0.15 m away.
LOST_BELOW = 0.7

# This warehouse looks the same after half a turn, so the laser alone cannot always tell two
# places apart. These favour places near the guess: points lost per metre and per radian away.
PER_METRE, PER_RADIAN = 0.02, 0.05

# Another place is a rival if it is at least this far away and scores almost as well. In 120
# recorded scans, the wrong aisle scored the same as the right one from inside it, and wrong
# places scored at least 0.06 lower everywhere else.
APART = 0.7  # metres
ALMOST = 0.08


class Locator:
    """Compares laser points with the walls and shelves on the map."""

    def __init__(self, layout):
        self.size = np.array(layout['size'])
        boxes = make_walls(layout) + layout['shelves']
        self.centres = np.array([(b['x'], b['y']) for b in boxes])
        self.halves = np.array([(b['length'] / 2, b['width'] / 2) for b in boxes])
        # Work out every distance once, because the search needs millions of them
        self.corner = -self.size / 2 - EDGE
        x, y = (np.arange(start, -start, CELL) for start in self.corner)
        self.table = self.measure(np.stack(np.meshgrid(x, y, indexing='ij'), axis=-1))

    def measure(self, places):
        """Work out how far each place is from the nearest mapped surface."""
        gap = np.abs(places[..., None, :] - self.centres) - self.halves
        outside = np.hypot(*np.moveaxis(np.maximum(gap, 0), -1, 0))
        inside = np.minimum(gap.max(axis=-1), 0)
        return np.abs(outside + inside).min(axis=-1).astype(np.float32)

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

    def search(self, guess, points):
        """
        Return the pose where the laser points fit the map best, and whether that is certain.

        It is not certain if another place, facing roughly the same way, fits almost as well.
        """
        points = np.asarray(points)

        # Try the whole floor roughly, with a few of the points
        length, width = self.size / 2 - 0.2
        poses = np.stack(np.meshgrid(
            np.arange(-length, length, 0.25),
            np.arange(-width, width, 0.25),
            np.arange(0, 2 * math.pi, math.radians(7.5)),
        ), axis=-1).reshape(-1, 3)
        in_shelf = (np.abs(poses[:, None, :2] - self.centres) < self.halves + 0.1).all(axis=-1)
        poses = poses[~in_shelf.any(axis=1)]
        _, distance = self.compare(poses, points[::8])
        poses = poses[np.argsort(distance)[:150]]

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
        score = fit - distance
        metres = np.hypot(poses[:, 0] - guess[0], poses[:, 1] - guess[1])
        radians = np.abs((poses[:, 2] - guess[2] + math.pi) % (2 * math.pi) - math.pi)
        best = (score - PER_METRE * metres - PER_RADIAN * radians).argmax()

        away = np.hypot(*(poses[:, :2] - poses[best, :2]).T)
        rivals = (away > APART) & (radians < math.pi / 2) & (score > score[best] - ALMOST)
        return tuple(float(value) for value in poses[best]), not rivals.any()
