"""Work out where a moving obstacle should be. Plain Python, so it can be tested without ROS."""

import math

PAUSE = 2.0  # seconds spent waiting at each end
GIVE_WAY = 5.0  # seconds to wait for the robot before backing off, so they cannot both be stuck
STOP_AHEAD = 0.7  # stop if the robot's centre is this close in front, in metres
STOP_BESIDE = 0.35  # or this close to the side of the path


class Track:
    """How far something has got along a straight line, and which way it is going."""

    def __init__(self, mover):
        """Start at one end, using the settings of one of the movers in layout.yaml."""
        self.start = mover['from']
        self.distance = math.dist(mover['from'], mover['to'])
        self.speed = mover['speed']
        self.ahead = [(b - a) / self.distance for a, b in zip(mover['from'], mover['to'])]
        # Half its size, along the line and across it
        x, y = abs(self.ahead[0]), abs(self.ahead[1])
        self.front = (x * mover['length'] + y * mover['width']) / 2
        self.side = (y * mover['length'] + x * mover['width']) / 2
        self.at = 0.0
        self.direction = 1
        self.pause = 0.0
        self.blocked = 0.0  # how long the robot has been in the way

    def is_blocked(self, robot):
        """Return True if the robot is in the way. Its x and y come first in robot."""
        if robot is None:
            return False
        x, y = robot[0] - self.start[0], robot[1] - self.start[1]
        beside = abs(x * self.ahead[1] - y * self.ahead[0]) - self.side
        along = x * self.ahead[0] + y * self.ahead[1]
        ahead = (along - self.at) * self.direction - self.front
        return beside < STOP_BESIDE and -2 * self.front < ahead < STOP_AHEAD

    def break_down(self, seconds):
        """Stand still for a while."""
        self.pause = seconds

    def step(self, seconds, robot=None):
        """Move on by the given time and return the new distance along the line."""
        if self.pause > 0:
            self.pause -= seconds
        elif self.is_blocked(robot):
            self.blocked += seconds
            if self.blocked > GIVE_WAY:
                self.direction = -self.direction
                self.blocked = 0.0
        else:
            self.blocked = 0.0
            self.at += self.direction * self.speed * seconds
            if not 0 < self.at < self.distance:
                self.at = min(max(self.at, 0.0), self.distance)
                self.direction = -self.direction
                self.pause = PAUSE
        return self.at
