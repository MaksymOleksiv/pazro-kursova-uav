"""Скорочення і згладжування шляху планувальника (розділ 8.3).

Дрону не треба відвідувати кожну клітину A*: спершу прибираються точки на
одній прямій, потім вершини, які можна «зрізати» без перетину перешкод.
"""
from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

from .collision import has_line_of_sight
from .grid import Cell, PlanningGrid


def remove_collinear(cells: Sequence[Cell]) -> List[Cell]:
    """Залишити тільки початок, кінець і клітини, де змінюється напрямок."""
    if len(cells) <= 2:
        return list(cells)
    result = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        d1 = (cur[0] - prev[0], cur[1] - prev[1])
        d2 = (nxt[0] - cur[0], nxt[1] - cur[1])
        if d1[0] * d2[1] - d1[1] * d2[0] != 0 or d1[0] * d2[0] + d1[1] * d2[1] < 0:
            result.append(cur)
    result.append(cells[-1])
    return result


def smooth_once(pgrid: PlanningGrid, vertices: Sequence[Cell]) -> List[Cell]:
    """Одна ітерація: вершина i+1 прибирається, якщо з i видно i+2.

    За ітерацію прибирається не більше кожної другої вершини, тому режими
    «одна ітерація» і «до припинення змін» дають різний результат.
    """
    if len(vertices) <= 2:
        return list(vertices)
    result = [vertices[0]]
    i = 0
    last = len(vertices) - 1
    while i < last:
        if i + 2 <= last and has_line_of_sight(pgrid, vertices[i], vertices[i + 2]):
            result.append(vertices[i + 2])
            i += 2
        else:
            result.append(vertices[i + 1])
            i += 1
    return result


def smooth_path(pgrid: PlanningGrid, cells: Sequence[Cell],
                max_iterations: Optional[int] = None) -> Tuple[List[Cell], int]:
    """Скоротити шлях і згладжувати його.

    max_iterations: 0 — згладжування вимкнене (лише прибираються точки на прямій),
    1 — одна ітерація, None — до припинення змін (базовий режим).
    Повертає вершини шляху і кількість виконаних ітерацій.
    """
    if max_iterations is not None and max_iterations < 0:
        raise ValueError("кількість ітерацій не може бути від'ємною")
    vertices = remove_collinear(cells)
    done = 0
    while max_iterations is None or done < max_iterations:
        smoothed = smooth_once(pgrid, vertices)
        if smoothed == vertices:
            break
        vertices = smoothed
        done += 1
    return vertices, done
