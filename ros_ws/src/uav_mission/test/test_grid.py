import math

import pytest

from conftest import empty_grid, grid_from_text
from uav_mission.core.grid import (UNKNOWN, GridMap, build_planning_grid,
                                   expand_to_include)


def test_world_to_cell_uses_floor_formula():
    grid = GridMap(10, 10, 0.5, -2.0, -1.0, tuple([0] * 100))
    assert grid.world_to_cell(-2.0, -1.0) == (0, 0)
    assert grid.world_to_cell(-1.51, -0.51) == (0, 0)
    assert grid.world_to_cell(-1.5, -0.5) == (1, 1)
    # floor, а не int(): точка лівіше початку карти дає від'ємний номер
    assert grid.world_to_cell(-2.1, -1.1) == (-1, -1)


def test_cell_to_world_returns_cell_center_and_round_trips():
    grid = GridMap(10, 10, 0.2, 1.0, 2.0, tuple([0] * 100))
    assert grid.cell_to_world((0, 0)) == pytest.approx((1.1, 2.1))
    for cell in [(0, 0), (3, 7), (9, 9)]:
        assert grid.world_to_cell(*grid.cell_to_world(cell)) == cell


def test_in_bounds():
    grid = empty_grid(3, 2)
    assert grid.in_bounds((2, 1))
    assert not grid.in_bounds((3, 1))
    assert not grid.in_bounds((0, -1))


@pytest.mark.parametrize("kwargs", [
    dict(width=2, height=2, resolution=0.1, origin_x=0, origin_y=0, data=(0, 0, 0)),
    dict(width=0, height=2, resolution=0.1, origin_x=0, origin_y=0, data=()),
    dict(width=1, height=1, resolution=0.0, origin_x=0, origin_y=0, data=(0,)),
])
def test_invalid_grid_is_rejected(kwargs):
    with pytest.raises(ValueError):
        GridMap(**kwargs)


def test_text_grid_bottom_line_is_row_zero():
    grid = grid_from_text("""
        #..
        ...
        ..#
    """)
    assert grid.value((2, 0)) == 100
    assert grid.value((0, 2)) == 100
    assert grid.value((0, 0)) == 0


def test_clearance_is_euclidean_distance_to_nearest_obstacle():
    grid = grid_from_text("""
        .....
        .....
        ..#..
        .....
        .....
    """, resolution=0.1)
    pgrid = build_planning_grid(grid, safety_margin=0.0)
    # відстань між центрами мінус пів клітини (до краю зайнятої клітини)
    assert pgrid.clearance_at((2, 2)) == 0.0
    assert pgrid.clearance_at((3, 2)) == pytest.approx(0.05)
    assert pgrid.clearance_at((3, 3)) == pytest.approx(0.1 * (math.sqrt(2) - 0.5))
    assert pgrid.clearance_at((4, 3)) == pytest.approx(0.1 * (math.sqrt(5) - 0.5))


def test_inflation_blocks_cells_closer_than_safety_margin():
    grid = grid_from_text("""
        #......
    """, resolution=0.1)
    pgrid = build_planning_grid(grid, safety_margin=0.25)
    blocked = [pgrid.is_blocked((c, 0)) for c in range(7)]
    # центр клітини 3 — рівно 0,25 м від краю перешкоди, тобто на межі відступу: вільна
    assert blocked == [True, True, True, False, False, False, False]
    assert pgrid.is_obstacle((0, 0)) and not pgrid.is_obstacle((1, 0))


def test_unknown_cells_are_not_blocked_but_marked():
    grid = grid_from_text("""
        ..??
    """)
    pgrid = build_planning_grid(grid, safety_margin=0.0)
    assert pgrid.is_unknown((2, 0))
    assert not pgrid.is_blocked((2, 0))
    assert not pgrid.is_unknown((0, 0))


def test_outside_map_is_blocked():
    pgrid = build_planning_grid(empty_grid(3, 3), safety_margin=0.0)
    assert pgrid.is_blocked((-1, 0))
    assert pgrid.is_obstacle((3, 3))
    assert pgrid.clearance_at((5, 5)) == 0.0


def test_map_without_obstacles_has_infinite_clearance():
    pgrid = build_planning_grid(empty_grid(3, 3), safety_margin=0.6)
    assert not any(pgrid.blocked)
    assert math.isinf(pgrid.clearance_at((1, 1)))


def test_negative_safety_margin_is_rejected():
    with pytest.raises(ValueError):
        build_planning_grid(empty_grid(2, 2), safety_margin=-0.1)


def test_expand_to_include_keeps_old_cells_in_place():
    grid = grid_from_text("""
        .#
        #.
    """, resolution=0.5)
    bigger = expand_to_include(grid, [(2.4, -0.7)], margin=0.0)
    # старі клітини лишилися за тими самими світовими координатами
    for cell in [(0, 0), (1, 0), (0, 1), (1, 1)]:
        x, y = grid.cell_to_world(cell)
        assert bigger.value(bigger.world_to_cell(x, y)) == grid.value(cell)
    assert bigger.in_bounds(bigger.world_to_cell(2.4, -0.7))
    assert bigger.value(bigger.world_to_cell(2.4, -0.7)) == UNKNOWN
    assert bigger.origin_y == pytest.approx(-1.0)


def test_expand_to_include_without_need_returns_same_grid():
    grid = empty_grid(10, 10, 0.1)
    assert expand_to_include(grid, [(0.5, 0.5)], margin=0.2) is grid


def test_scan_endpoints_in_map_frame():
    from uav_mission.core.grid import scan_endpoints
    # 4 промені: 0°, 90°, 180°, 270°; датчик у (1, 2), повернутий на 90°
    ranges = [1.0, float("inf"), 0.1, 3.0]
    points = scan_endpoints(ranges, 0.0, math.pi / 2, 0.5, 10.0, 1.0, 2.0, math.pi / 2)
    assert len(points) == 2  # inf і 0.1 (< range_min) відкинуто
    assert points[0] == pytest.approx((1.0, 3.0))  # промінь 0° після повороту дивиться в +y
    assert points[1] == pytest.approx((4.0, 2.0))  # промінь 270° → +x


def test_scan_endpoints_respects_max_range_and_nan():
    from uav_mission.core.grid import scan_endpoints
    ranges = [2.0, 6.0, float("nan"), 10.0]
    points = scan_endpoints(ranges, 0.0, 0.1, 0.5, 10.0, 0.0, 0.0, 0.0, max_range=5.0)
    assert len(points) == 1  # 6.0 > max_range, nan, 10.0 = range_max (немає відбиття)


def test_with_occupied_points_marks_cells_and_ignores_outside():
    from uav_mission.core.grid import with_occupied_points
    grid = empty_grid(5, 5, 0.1)
    marked = with_occupied_points(grid, [(0.25, 0.15), (5.0, 5.0)])
    assert marked.value((2, 1)) == 100
    assert sum(1 for v in marked.data if v == 100) == 1
    assert grid.value((2, 1)) == 0  # вихідна карта не змінюється
    assert with_occupied_points(grid, [(9.0, 9.0)]) is grid
