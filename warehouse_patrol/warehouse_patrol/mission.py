"""Decide where the robot goes next. Plain Python, so it can be tested without ROS."""

from dataclasses import replace

RETURN = 'return_to_start'


def run_patrol(route, laps, visit):
    """
    Visit every waypoint on every lap, yielding a Leg after each trip.

    One failure is skipped. After too many in a row something is probably wrong,
    so the robot goes back to where it started and the patrol ends early.

    visit(lap, waypoint) drives to one waypoint and returns a Leg.
    """
    failures = 0
    for lap in range(1, laps + 1):
        for waypoint in route.waypoints:
            leg = visit(lap, waypoint)
            yield leg
            failures = 0 if leg.result == 'reached' else failures + 1
            if failures == route.max_failures:
                yield visit(lap, replace(route.start, name=RETURN))
                return
