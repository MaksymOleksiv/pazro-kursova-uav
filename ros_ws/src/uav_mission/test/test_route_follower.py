import math

import pytest

from uav_mission.core.follower import FollowerParams, PathFollower, speed_for_distance
from uav_mission.core.route import (WaypointSequence, is_reached, parse_offsets,
                                    point_error, to_absolute)

R12 = [5.8, -1.1, 8.2, -0.1, 7.0, 1.4, 5.2, 0.5, 4.0, -0.4]


def test_parse_route_r12():
    points = parse_offsets(R12)
    assert len(points) == 5
    assert points[0] == (5.8, -1.1) and points[-1] == (4.0, -0.4)


@pytest.mark.parametrize("flat", [[1.0, 2.0, 3.0], [1, 1, 2, 2, 3, 3]])
def test_invalid_route_rejected(flat):
    with pytest.raises(ValueError):
        parse_offsets(flat)


def test_to_absolute_with_both_signs():
    offsets = [(1.0, -2.0)]
    assert to_absolute(offsets, (10.0, 5.0)) == [(11.0, 3.0)]
    assert to_absolute(offsets, (10.0, 5.0), sign=-1.0) == [(9.0, 7.0)]
    with pytest.raises(ValueError):
        to_absolute(offsets, (0.0, 0.0), sign=2.0)


def test_point_error_and_reached():
    assert point_error((3.0, 4.0), (0.0, 0.0)) == pytest.approx(5.0)
    assert is_reached((0.2, 0.0), (0.0, 0.0), 0.2)
    assert not is_reached((0.21, 0.0), (0.0, 0.0), 0.2)
    with pytest.raises(ValueError):
        is_reached((0, 0), (0, 0), 0.0)


def test_waypoint_sequence_flow():
    seq = WaypointSequence([(1.0, 0.0), (2.0, 0.0)])
    assert seq.current == (1.0, 0.0) and not seq.finished
    assert seq.mark_reached((1.1, 0.0)) == pytest.approx(0.1)
    assert seq.current == (2.0, 0.0)
    seq.mark_reached((2.0, 0.05))
    assert seq.finished and seq.current is None
    assert seq.errors == pytest.approx([0.1, 0.05])
    with pytest.raises(RuntimeError):
        seq.mark_reached((0.0, 0.0))
    with pytest.raises(ValueError):
        WaypointSequence([])


@pytest.mark.parametrize("kwargs", [
    dict(min_speed=0.0), dict(min_speed=1.0, max_speed=0.5), dict(gain=0.0),
    dict(switch_radius=-1.0),
])
def test_invalid_follower_params(kwargs):
    with pytest.raises(ValueError):
        FollowerParams(**kwargs)


def test_speed_is_limited_and_slows_near_target():
    params = FollowerParams(max_speed=0.8, min_speed=0.1, gain=0.8)
    assert speed_for_distance(10.0, params) == pytest.approx(0.8)
    assert speed_for_distance(0.5, params) == pytest.approx(0.4)
    assert speed_for_distance(0.01, params) == pytest.approx(0.1)


def test_follower_without_path_commands_zero():
    follower = PathFollower(FollowerParams())
    assert follower.step((0.0, 0.0)) == (0.0, 0.0)
    assert not follower.has_path
    with pytest.raises(ValueError):
        follower.set_path([])


def test_follower_heads_to_next_vertex_and_switches():
    follower = PathFollower(FollowerParams(max_speed=0.8, switch_radius=0.3))
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    vx, vy = follower.step((0.0, 0.0))
    assert vx == pytest.approx(0.8) and vy == pytest.approx(0.0)
    # у межах switch_radius від проміжної вершини — уже до наступної
    vx, vy = follower.step((1.8, 0.0))
    assert vy > 0 and abs(vx) < vy
    assert follower.remaining == [(2.0, 2.0)]


def test_follower_never_exceeds_max_speed():
    follower = PathFollower(FollowerParams(max_speed=0.6))
    follower.set_path([(0.0, 0.0), (30.0, 40.0)])
    for pos in [(0.0, 0.0), (5.0, 1.0), (29.0, 39.0), (30.0, 39.9)]:
        vx, vy = follower.step(pos)
        assert math.hypot(vx, vy) <= 0.6 + 1e-9


def test_follower_at_target_and_clear():
    follower = PathFollower(FollowerParams())
    follower.set_path([(1.0, 1.0)])
    assert follower.step((1.0, 1.0)) == (0.0, 0.0)
    follower.clear()
    assert not follower.has_path
