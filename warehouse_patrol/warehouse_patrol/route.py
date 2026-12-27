"""Load and check the patrol route. Plain Python, so it can be tested without ROS."""

from dataclasses import dataclass
import math

import yaml


@dataclass(frozen=True)
class Waypoint:
    """A named place for the robot to visit."""

    name: str
    x: float
    y: float
    yaw: float  # radians


@dataclass(frozen=True)
class Route:
    """Where the robot starts, and the places it visits on each lap."""

    start: Waypoint
    waypoints: list[Waypoint]
    timeout: float  # seconds allowed per waypoint
    max_failures: int  # failures in a row before giving up


def _waypoint(data):
    missing = {'name', 'x', 'y'} - data.keys()
    if missing:
        raise ValueError(f'waypoint {data} is missing: {", ".join(sorted(missing))}')
    return Waypoint(
        name=str(data['name']),
        x=float(data['x']),
        y=float(data['y']),
        yaw=math.radians(float(data.get('yaw', 0.0))),
    )


def load_route(path):
    """Read a route file, raising ValueError if it cannot be used."""
    with open(path) as f:
        data = yaml.safe_load(f)
    if not data.get('waypoints'):
        raise ValueError('the route needs at least one waypoint')
    timeout = float(data.get('timeout', 90))
    if timeout <= 0:
        raise ValueError('timeout must be more than 0')
    max_failures = int(data.get('max_failures', 2))
    if max_failures < 1:
        raise ValueError('max_failures must be at least 1')
    return Route(
        start=_waypoint(data['start']),
        waypoints=[_waypoint(w) for w in data['waypoints']],
        timeout=timeout,
        max_failures=max_failures,
    )
