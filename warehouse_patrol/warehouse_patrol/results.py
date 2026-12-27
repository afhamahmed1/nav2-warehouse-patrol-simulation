"""Record how each leg of the patrol went. Plain Python, no ROS."""

import csv
from dataclasses import asdict, dataclass, fields
from pathlib import Path


# The robot's corners are this far from its laser, in metres. If the laser saw something
# closer than this, the robot touched it or came within a few centimetres.
ROBOT_EDGE = 0.19


@dataclass(frozen=True)
class Leg:
    """One trip to one waypoint."""

    lap: int
    waypoint: str
    result: str  # 'reached', 'bumped', 'failed' or 'timeout'
    seconds: float
    metres: float  # distance driven, from the wheels
    closest: float  # metres from the laser to the nearest thing it saw


def check_for_bump(result, closest):
    """Arriving does not count as a success if the robot hit something on the way."""
    return 'bumped' if result == 'reached' and closest < ROBOT_EDGE else result


def save_csv(legs, path):
    """Write one row per leg."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=[field.name for field in fields(Leg)])
        writer.writeheader()
        writer.writerows(asdict(leg) for leg in legs)


def summary(legs):
    """Describe the whole patrol in one line."""
    if not legs:
        return 'No waypoints were attempted'
    reached = sum(leg.result == 'reached' for leg in legs)
    seconds = sum(leg.seconds for leg in legs)
    metres = sum(leg.metres for leg in legs)
    return (
        f'Reached {reached} of {len(legs)} waypoints, driving {metres:.0f} m '
        f'in {seconds:.0f} simulated seconds'
    )
