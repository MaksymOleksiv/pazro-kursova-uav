import pytest

from conftest import empty_grid, grid_from_text
from uav_mission.core.collision import (first_blocked_segment, has_line_of_sight,
                                        nearest_segment, path_is_clear,
                                        point_segment_distance, supercover_line)
from uav_mission.core.grid import build_planning_grid
from uav_mission.core.planners import create_planner
from uav_mission.core.smoothing import remove_collinear, smooth_once, smooth_path

STAIRCASE = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3),
             (4, 3), (4, 4), (5, 4), (5, 5), (6, 5), (6, 6)]


def test_supercover_horizontal_line():
    assert supercover_line((0, 0), (3, 0)) == [(0, 0), (1, 0), (2, 0), (3, 0)]


def test_supercover_exact_corner_includes_both_side_cells():
    cells = supercover_line((0, 0), (1, 1))
    assert set(cells) == {(0, 0), (1, 0), (0, 1), (1, 1)}


def test_supercover_is_symmetric_in_cells():
    assert set(supercover_line((0, 0), (5, 2))) == set(supercover_line((5, 2), (0, 0)))


def test_line_of_sight_blocked_by_wall():
    grid = grid_from_text("""
        .....
        ..#..
        .....
    """)
    pgrid = build_planning_grid(grid, 0.0)
    assert not has_line_of_sight(pgrid, (0, 1), (4, 1))
    assert has_line_of_sight(pgrid, (0, 0), (4, 0))


def test_diagonal_between_two_obstacles_has_no_line_of_sight():
    grid = grid_from_text("""
        .#
        #.
    """)
    pgrid = build_planning_grid(grid, 0.0)
    assert not has_line_of_sight(pgrid, (0, 0), (1, 1))


def test_remove_collinear():
    assert remove_collinear([(0, 0), (1, 0), (2, 0), (3, 0)]) == [(0, 0), (3, 0)]
    assert remove_collinear([(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]) == \
        [(0, 0), (2, 0), (2, 2)]
    assert remove_collinear([(0, 0)]) == [(0, 0)]


def test_remove_collinear_keeps_reversal():
    assert remove_collinear([(0, 0), (1, 0), (0, 0)]) == [(0, 0), (1, 0), (0, 0)]


def test_smoothing_modes_differ_on_staircase():
    pgrid = build_planning_grid(empty_grid(10, 10), 0.0)
    off, off_iters = smooth_path(pgrid, STAIRCASE, max_iterations=0)
    one, one_iters = smooth_path(pgrid, STAIRCASE, max_iterations=1)
    full, full_iters = smooth_path(pgrid, STAIRCASE, max_iterations=None)
    assert off == STAIRCASE and off_iters == 0
    assert one_iters == 1 and 2 < len(one) < len(off)
    assert full == [(0, 0), (6, 6)] and full_iters > 1


def test_smooth_once_without_shortcut_keeps_path():
    grid = grid_from_text("""
        ...
        .#.
        ...
    """)
    pgrid = build_planning_grid(grid, 0.0)
    path = [(0, 1), (0, 2), (2, 2)]
    assert smooth_once(pgrid, path) == path


def test_smoothed_planner_path_stays_clear_of_obstacles():
    grid = grid_from_text("""
        ....................
        ....................
        ........#...........
        ........#...........
        ........#.....#.....
        ........#.....#.....
        ..............#.....
        ..............#.....
    """)
    pgrid = build_planning_grid(grid, safety_margin=0.1)
    result = create_planner("C").plan(pgrid, (0, 0), (19, 0))
    assert result.success
    vertices, _ = smooth_path(pgrid, result.cells)
    assert vertices[0] == (0, 0) and vertices[-1] == (19, 0)
    assert len(vertices) < len(result.cells)
    assert path_is_clear(pgrid, vertices)


def test_first_blocked_segment():
    grid = grid_from_text("""
        .....
        ...#.
        .....
    """)
    pgrid = build_planning_grid(grid, 0.0)
    path = [(0, 0), (4, 0), (4, 1), (0, 1)]
    assert first_blocked_segment(pgrid, path) == 2
    assert not path_is_clear(pgrid, path)
    assert first_blocked_segment(pgrid, path[:3]) == -1


def test_negative_iterations_rejected():
    pgrid = build_planning_grid(empty_grid(3, 3), 0.0)
    with pytest.raises(ValueError):
        smooth_path(pgrid, [(0, 0), (1, 1)], max_iterations=-1)


def test_point_segment_distance():
    assert point_segment_distance((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)
    assert point_segment_distance((3.0, 0.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)
    assert point_segment_distance((1.0, 1.0), (0.0, 0.0), (0.0, 0.0)) == pytest.approx(2 ** 0.5)


def test_nearest_segment():
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    assert nearest_segment((1.0, -0.1), path) == 0
    assert nearest_segment((2.1, 1.0), path) == 1
    assert nearest_segment((1.0, 2.2), path) == 2
    assert nearest_segment((5.0, 5.0), [(0.0, 0.0)]) == 0
