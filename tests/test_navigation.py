import math

import pytest

from floorfetch.navigation import RoomMap
from floorfetch.scenarios import scenario


def test_route_has_clearance_between_waypoints():
    room = RoomMap()
    start, goal = (-1.12, -0.58), (1.05, 0.41)
    assert not room.clear(start, goal)
    route = room.plan(start, goal)
    assert len(route) > 1 and route[-1] == goal
    assert all(room.clear(a, b) for a, b in zip([start] + route, route))


@pytest.mark.parametrize("point", [(0, 0), (-2.25, 0), (0.3, 0.2)])
def test_blocked_goal_is_rejected(point):
    with pytest.raises(ValueError):
        RoomMap().plan((-1, 0), point)


def test_corner_grazing_segment_has_no_clearance():
    room = RoomMap()
    assert not room.clear((-0.74, -0.82), (0.74, 0.82))
    assert room.clear((-0.8, 0.9), (0.8, 0.9))


def test_scenarios_are_deterministic_and_paired_by_content():
    c = scenario("remote", 0, 17)
    assert c == scenario("remote", 0, 17)
    assert c.digest != scenario("remote", 1, 17).digest
    assert math.dist(c.target_xy, (c.nominal_xy[0] + 0.38, c.nominal_xy[1])) < 0.012
