from warehouse_patrol.mission import run_patrol
from warehouse_patrol.results import Leg
from warehouse_patrol.route import Route, Waypoint

ROUTE = Route(
    start=Waypoint('dock', 0.0, 0.0, 0.0),
    waypoints=[Waypoint(name, 1.0, 1.0, 0.0) for name in 'abcd'],
    timeout=90,
    max_failures=2,
)


def patrol(laps, *failing):
    """Return the names visited. failing lists the trips that go wrong, counting from 0."""
    names = []

    def visit(lap, waypoint):
        result = 'failed' if len(names) in failing else 'reached'
        names.append(waypoint.name)
        return Leg(lap, waypoint.name, result, 1.0, 1.0, closest=1.0, off_by=0.0, corrections=0)

    legs = list(run_patrol(ROUTE, laps, visit))
    assert [leg.waypoint for leg in legs] == names
    return names


def test_every_waypoint_is_visited_on_every_lap():
    assert patrol(2) == list('abcdabcd')


def test_a_single_failure_is_skipped():
    assert patrol(1, 1) == list('abcd')


def test_separate_failures_do_not_end_the_patrol():
    assert patrol(1, 0, 2) == list('abcd')


def test_two_failures_in_a_row_send_the_robot_back():
    assert patrol(2, 1, 2) == ['a', 'b', 'c', 'return_to_start']


def test_failures_are_counted_across_laps():
    assert patrol(2, 3, 4) == ['a', 'b', 'c', 'd', 'a', 'return_to_start']


def test_the_patrol_ends_even_if_the_robot_cannot_get_back():
    assert patrol(1, 0, 1, 2) == ['a', 'b', 'return_to_start']
