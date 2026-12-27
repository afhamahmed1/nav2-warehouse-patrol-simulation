import pytest
from warehouse_patrol.track import GIVE_WAY, PAUSE, Track

FORKLIFT = {'from': [0.0, 0.0], 'to': [0.0, 4.0], 'length': 0.5, 'width': 0.6, 'speed': 0.5}
WORKER = {'from': [2.0, 0.0], 'to': [-2.0, 0.0], 'length': 0.4, 'width': 0.4, 'speed': 0.5}


def test_drives_at_the_set_speed():
    track = Track(FORKLIFT)
    for _ in range(20):
        track.step(0.1)
    assert track.at == pytest.approx(1.0)


def test_pauses_and_turns_around_at_each_end():
    track = Track(FORKLIFT)
    assert track.step(10.0) == 4.0
    assert track.step(PAUSE) == 4.0
    assert track.step(1.0) == pytest.approx(3.5)
    assert track.step(10.0) == 0.0


@pytest.mark.parametrize('robot, moves', [
    (None, True),
    ((0.0, 0.8), False),  # right in front
    ((0.0, 3.0), True),  # in front, but far away
    ((0.5, 0.8), False),  # in front and slightly to the side
    ((1.5, 0.8), True),  # well to the side
    ((0.0, -1.0), True),  # behind
])
def test_stops_only_when_the_robot_is_in_the_way(robot, moves):
    assert (Track(FORKLIFT).step(0.1, robot) > 0) == moves


def test_carries_on_once_the_robot_has_gone():
    track = Track(FORKLIFT)
    assert track.step(1.0, (0.0, 0.8)) == 0.0
    assert track.step(1.0, (3.0, 0.8)) == pytest.approx(0.5)


def test_backs_off_if_the_robot_stays_in_the_way():
    track = Track(FORKLIFT)
    track.step(4.0)  # to y = 2
    robot = (0.0, 2.8)
    track.step(GIVE_WAY, robot)
    assert track.at == 2.0
    track.step(0.1, robot)  # out of patience, so it turns around
    track.step(1.0, robot)
    assert track.at == pytest.approx(1.5)


def test_works_in_any_direction():
    track = Track(WORKER)  # drives west
    assert track.step(1.0) == pytest.approx(0.5)  # at x = 1.5
    assert track.is_blocked((0.9, 0.0))
    assert not track.is_blocked((2.5, 0.0))  # behind
    assert not track.is_blocked((0.9, 1.0))  # well to the side


def test_stands_still_while_broken_down():
    track = Track(FORKLIFT)
    track.break_down(3.0)
    assert track.step(3.0) == 0.0
    assert track.step(1.0) == pytest.approx(0.5)
