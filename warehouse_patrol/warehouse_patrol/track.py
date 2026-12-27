"""Work out where the forklift should be. Plain Python, so it can be tested without ROS."""

PAUSE = 2.0  # seconds spent waiting at each end
STOP_AHEAD = 0.7  # stop if the robot's centre is this close in front, in metres
STOP_BESIDE = 0.35  # or this close to the side of the forklift's path


class Track:
    """The forklift's position on its track, and which way it is going."""

    def __init__(self, forklift):
        """Start at the south end, using the forklift settings from layout.yaml."""
        self.forklift = forklift
        self.y = forklift['y_min']
        self.direction = 1
        self.pause = 0.0

    def is_blocked(self, robot):
        """Return True if the robot, given as (x, y), is in the forklift's way."""
        if robot is None:
            return False
        beside = abs(robot[0] - self.forklift['x']) - self.forklift['length'] / 2
        ahead = (robot[1] - self.y) * self.direction - self.forklift['width'] / 2
        return beside < STOP_BESIDE and -self.forklift['width'] < ahead < STOP_AHEAD

    def step(self, seconds, robot=None):
        """Move on by the given time and return the new y position."""
        if self.pause > 0:
            self.pause -= seconds
        elif not self.is_blocked(robot):
            self.y += self.direction * self.forklift['speed'] * seconds
            if not self.forklift['y_min'] < self.y < self.forklift['y_max']:
                self.y = min(max(self.y, self.forklift['y_min']), self.forklift['y_max'])
                self.direction = -self.direction
                self.pause = PAUSE
        return self.y
