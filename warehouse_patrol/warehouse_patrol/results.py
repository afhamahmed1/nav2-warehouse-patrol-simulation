"""Record how each leg of the patrol went. Plain Python, no ROS."""

import csv
from dataclasses import asdict, dataclass, fields
from pathlib import Path


# The robot's corners are this far from its laser, in metres. If the laser saw something
# closer than this, the robot touched it or came within a few centimetres.
ROBOT_EDGE = 0.19

ARRIVED_WITHIN = 0.5  # metres from the waypoint


@dataclass(frozen=True)
class Leg:
    """One trip to one waypoint."""

    lap: int
    waypoint: str
    result: str  # 'reached', 'bumped', 'missed' or 'timeout'
    seconds: float
    metres: float  # distance driven, from the wheels
    closest: float  # metres from the laser to the nearest thing it saw
    off_by: float  # metres from the waypoint to where the robot really stopped
    corrections: int  # times the robot was lost and found itself again
    accidents: str = ''  # what went wrong on the way


def judge(result, closest, off_by):
    """Arriving only counts if the robot is really there and hit nothing on the way."""
    if result == 'reached' and off_by > ARRIVED_WITHIN:
        return 'missed'
    if result == 'reached' and closest < ROBOT_EDGE:
        return 'bumped'
    return result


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
