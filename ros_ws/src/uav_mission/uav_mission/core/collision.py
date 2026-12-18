"""Перевірка, чи відрізок шляху не проходить крізь заблоковані клітини."""
from __future__ import annotations

import math
from typing import List, Sequence

from .grid import Cell, PlanningGrid, Point


def supercover_line(a: Cell, b: Cell) -> List[Cell]:
    """Усі клітини, яких торкається відрізок між центрами клітин a і b.

    Якщо відрізок проходить точно через кут, повертаються обидві сусідні клітини,
    щоб діагональ не «прослизала» між двома перешкодами.
    """
    x, y = a
    x1, y1 = b
    dx, dy = abs(x1 - x), abs(y1 - y)
    sx = 1 if x1 > x else -1
    sy = 1 if y1 > y else -1
    cells = [(x, y)]
    nx = ny = 0
    while nx < dx or ny < dy:
        decision = (1 + 2 * nx) * dy - (1 + 2 * ny) * dx
        if decision == 0:
            cells.append((x + sx, y))
            cells.append((x, y + sy))
            x += sx
            y += sy
            nx += 1
            ny += 1
        elif decision < 0:
            x += sx
            nx += 1
        else:
            y += sy
            ny += 1
        cells.append((x, y))
    return cells


def has_line_of_sight(pgrid: PlanningGrid, a: Cell, b: Cell) -> bool:
    """Відрізок a→b вільний. Початкова клітина не перевіряється: дрон уже там."""
    return not any(pgrid.is_blocked(c) for c in supercover_line(a, b)[1:])


def path_is_clear(pgrid: PlanningGrid, cells: Sequence[Cell]) -> bool:
    """Чи залишається шлях (ламана по вершинах) вільним на оновленій карті."""
    return all(has_line_of_sight(pgrid, a, b) for a, b in zip(cells, cells[1:]))


def first_blocked_segment(pgrid: PlanningGrid, cells: Sequence[Cell]) -> int:
    """Номер першого заблокованого відрізка або -1, якщо шлях вільний."""
    for i, (a, b) in enumerate(zip(cells, cells[1:])):
        if not has_line_of_sight(pgrid, a, b):
            return i
    return -1


def point_segment_distance(p: Point, a: Point, b: Point) -> float:
    """Відстань від точки p до відрізка ab."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def nearest_segment(p: Point, path: Sequence[Point]) -> int:
    """Номер відрізка ламаної, найближчого до точки p (0 для шляху з однієї точки)."""
    best, best_i = math.inf, 0
    for i, (a, b) in enumerate(zip(path, path[1:])):
        d = point_segment_distance(p, a, b)
        if d < best:
            best, best_i = d, i
    return best_i
