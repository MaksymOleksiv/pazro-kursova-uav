import math

import pytest

from conftest import empty_grid, grid_from_text
from uav_mission.core.grid import FREE, OCCUPIED, GridMap, build_planning_grid
from uav_mission.core.planners import (PRESETS, BestFirstPlanner, create_planner,
                                       diagonal, euclidean, manhattan, zero)


def wall_map() -> GridMap:
    """Поле 40×30 зі стіною посередині, прохід зверху."""
    width, height = 40, 30
    data = [FREE] * (width * height)
    for row in range(0, 24):
        data[row * width + 20] = OCCUPIED
    return GridMap(width, height, 0.1, 0.0, 0.0, tuple(data))


def assert_valid_path(pgrid, result, start, goal, connectivity=8):
    assert result.success, result.message
    assert result.cells[0] == start and result.cells[-1] == goal
    for a, b in zip(result.cells, result.cells[1:]):
        dc, dr = abs(a[0] - b[0]), abs(a[1] - b[1])
        assert max(dc, dr) == 1
        if connectivity == 4:
            assert dc + dr == 1
    assert not any(pgrid.is_blocked(c) for c in result.cells[1:])


def test_heuristics():
    assert manhattan((0, 0), (3, 4)) == 7
    assert diagonal((0, 0), (3, 4)) == pytest.approx(1 + 3 * math.sqrt(2))
    assert euclidean((0, 0), (3, 4)) == pytest.approx(5)
    assert zero((0, 0), (3, 4)) == 0


def test_variant_c_preset_matches_appendix_v():
    planner = create_planner("C")
    assert (planner.heuristic, planner.connectivity, planner.weight) == ("diagonal", 8, 1.5)
    assert set(PRESETS) == {"A", "B", "C", "D"}


@pytest.mark.parametrize("kwargs", [
    dict(heuristic="unknown"), dict(connectivity=6), dict(weight=0.5), dict(unknown_cost=0.5),
])
def test_invalid_planner_parameters(kwargs):
    with pytest.raises(ValueError):
        BestFirstPlanner(**kwargs)


def test_unknown_preset_is_rejected():
    with pytest.raises(ValueError):
        create_planner("Z")


def test_open_field_diagonal_path_is_optimal():
    pgrid = build_planning_grid(empty_grid(20, 20), 0.0)
    result = create_planner("B").plan(pgrid, (0, 0), (10, 4))
    assert_valid_path(pgrid, result, (0, 0), (10, 4))
    assert result.cost == pytest.approx(diagonal((0, 0), (10, 4)))
    assert result.diagonal_moves == 4 and result.straight_moves == 6


def test_four_connected_manhattan_has_no_diagonal_moves():
    pgrid = build_planning_grid(empty_grid(20, 20), 0.0)
    result = create_planner("A").plan(pgrid, (0, 0), (7, 5))
    assert_valid_path(pgrid, result, (0, 0), (7, 5), connectivity=4)
    assert result.diagonal_moves == 0
    assert result.cost == pytest.approx(12)


def test_all_algorithms_go_around_the_wall():
    pgrid = build_planning_grid(wall_map(), safety_margin=0.2)
    for preset in "ABCD":
        planner = create_planner(preset)
        result = planner.plan(pgrid, (5, 5), (35, 5))
        assert_valid_path(pgrid, result, (5, 5), (35, 5), planner.connectivity)
        assert max(c[1] for c in result.cells) > 23  # обійшов стіну (row 0..23) зверху


def test_weighted_astar_expands_fewer_cells_with_bounded_cost():
    pgrid = build_planning_grid(wall_map(), safety_margin=0.2)
    optimal = create_planner("B").plan(pgrid, (5, 5), (35, 5))
    weighted = create_planner("C").plan(pgrid, (5, 5), (35, 5))
    dijkstra = create_planner("D").plan(pgrid, (5, 5), (35, 5))
    assert weighted.expanded <= optimal.expanded <= dijkstra.expanded
    assert dijkstra.cost == pytest.approx(optimal.cost)
    assert optimal.cost <= weighted.cost <= 1.5 * optimal.cost + 1e-9


def test_diagonal_through_obstacle_corner_is_forbidden():
    grid = grid_from_text("""
        .#
        #.
    """)
    pgrid = build_planning_grid(grid, 0.0)
    result = create_planner("B").plan(pgrid, (0, 0), (1, 1))
    assert not result.success


def test_goal_inside_safety_margin_fails_with_message():
    grid = grid_from_text("""
        .....#
    """)
    pgrid = build_planning_grid(grid, safety_margin=0.15)
    result = create_planner("C").plan(pgrid, (0, 0), (4, 0))
    assert not result.success
    assert "відступу" in result.message


def test_enclosed_goal_is_unreachable():
    grid = grid_from_text("""
        .......
        ...###.
        ...#.#.
        ...###.
        .......
    """)
    pgrid = build_planning_grid(grid, 0.0)
    result = create_planner("C").plan(pgrid, (0, 0), (4, 2))
    assert not result.success
    assert result.expanded > 0


def test_start_in_obstacle_fails():
    grid = grid_from_text("#...")
    pgrid = build_planning_grid(grid, 0.0)
    assert not create_planner("C").plan(pgrid, (0, 0), (3, 0)).success


def test_start_inside_safety_margin_escapes_away_from_obstacle():
    grid = grid_from_text("""
        ..........
        ..........
        #.........
        ..........
        ..........
    """, resolution=0.1)
    pgrid = build_planning_grid(grid, safety_margin=0.25)
    start = (1, 2)
    assert pgrid.is_blocked(start)
    result = create_planner("C").plan(pgrid, start, (9, 2))
    assert result.success
    clearances = [pgrid.clearance_at(c) for c in result.cells]
    # поки дрон у зоні відступу, кожен крок віддаляє його від перешкоди
    for a, b, cell in zip(clearances, clearances[1:], result.cells[1:]):
        if pgrid.is_blocked(cell):
            assert b > a


def test_unknown_cells_cost_more():
    grid = grid_from_text("""
        ..........
        ..??????..
        ..??????..
    """)
    pgrid = build_planning_grid(grid, 0.0)
    # Без штрафу найкоротше йти нижнім рядком крізь невідомі клітини
    blind = create_planner("B", unknown_cost=1.0).plan(pgrid, (0, 0), (9, 0))
    assert blind.cost == pytest.approx(9)
    assert any(pgrid.is_unknown(c) for c in blind.cells)
    # Зі штрафом дешевше обійти невідому зону верхнім рядком
    cautious = create_planner("B", unknown_cost=3.0).plan(pgrid, (0, 0), (9, 0))
    assert cautious.success
    assert not any(pgrid.is_unknown(c) for c in cautious.cells)


def test_max_expansions_limits_search():
    pgrid = build_planning_grid(empty_grid(50, 50), 0.0)
    result = create_planner("D", max_expansions=10).plan(pgrid, (0, 0), (49, 49))
    assert not result.success and result.expanded == 10
