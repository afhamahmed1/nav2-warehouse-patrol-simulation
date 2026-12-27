"""Record how each leg of the patrol went. Plain Python, no ROS."""

import csv
from dataclasses import asdict, dataclass, fields
from pathlib import Path


@dataclass(frozen=True)
class Leg:
    """One trip to one waypoint."""

    lap: int
    waypoint: str
    result: str  # 'reached', 'failed' or 'timeout'
    seconds: float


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
    return f'Reached {reached} of {len(legs)} waypoints in {seconds:.0f} simulated seconds'
