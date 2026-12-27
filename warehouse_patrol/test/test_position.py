import math

import pytest
from warehouse_patrol.position import agree


@pytest.mark.parametrize('other, same', [
    ((1.1, 2.0, 3.1), True),
    ((1.0, 2.0, 3.1 - 2 * math.pi), True),  # the same direction, written another way
    ((1.4, 2.0, 3.1), False),  # too far away
    ((1.0, 2.0, 2.5), False),  # facing another way
])
def test_two_poses_agree_if_they_are_close(other, same):
    assert agree((1.0, 2.0, 3.1), other) == same
