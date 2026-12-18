"""Пошук шляху на сітці: A*, Weighted A* і Dijkstra одним класом.

Усі алгоритми Додатку В відрізняються лише евристикою, моделлю сусідства та
вагою h, тому це параметри одного планувальника. Замінити алгоритм можна
конфігурацією, без змін у вузлах місії (NFR-8).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Callable, Dict, Optional, Protocol, Tuple

from .grid import Cell, PlanningGrid

SQRT2 = math.sqrt(2.0)

Heuristic = Callable[[Cell, Cell], float]


def manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def diagonal(a: Cell, b: Cell) -> float:
    """Октильна відстань: точна довжина шляху на 8-зв'язній сітці без перешкод."""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def euclidean(a: Cell, b: Cell) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def zero(a: Cell, b: Cell) -> float:
    return 0.0


HEURISTICS: Dict[str, Heuristic] = {
    "manhattan": manhattan,
    "diagonal": diagonal,
    "euclidean": euclidean,
    "none": zero,
}

_MOVES_4 = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0))
_MOVES_8 = _MOVES_4 + ((1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))


@dataclass(frozen=True)
class PlanResult:
    success: bool
    cells: Tuple[Cell, ...] = ()
    cost: float = 0.0  # у клітинах (горизонтальний крок = 1)
    expanded: int = 0  # кількість розгорнутих клітин
    straight_moves: int = 0
    diagonal_moves: int = 0
    message: str = ""


class GridPlanner(Protocol):
    name: str

    def plan(self, pgrid: PlanningGrid, start: Cell, goal: Cell) -> PlanResult:
        ...


@dataclass
class BestFirstPlanner:
    """f(n) = g(n) + weight · h(n), формула (7) методички."""

    name: str = "weighted_astar"
    heuristic: str = "diagonal"
    connectivity: int = 8
    weight: float = 1.5
    unknown_cost: float = 2.0  # множник вартості кроку в невідому клітину
    max_expansions: Optional[int] = None
    _h: Heuristic = field(init=False, repr=False)

    def __post_init__(self) -> None:
        if self.heuristic not in HEURISTICS:
            raise ValueError(f"невідома евристика {self.heuristic!r}, "
                             f"доступні: {sorted(HEURISTICS)}")
        if self.connectivity not in (4, 8):
            raise ValueError("модель сусідства має бути 4 або 8")
        if self.weight < 1.0:
            raise ValueError("вага евристики має бути не меншою за 1")
        if self.unknown_cost < 1.0:
            raise ValueError("множник вартості невідомих клітин має бути не меншим за 1")
        self._h = HEURISTICS[self.heuristic]

    def plan(self, pgrid: PlanningGrid, start: Cell, goal: Cell) -> PlanResult:
        if pgrid.is_obstacle(start):
            return PlanResult(False, message="старт у зайнятій клітині або поза картою")
        if pgrid.is_blocked(goal):
            return PlanResult(False, message="ціль у межах безпечного відступу або поза картою")

        moves = _MOVES_8 if self.connectivity == 8 else _MOVES_4
        h = self._h
        weight = self.weight
        g: Dict[Cell, float] = {start: 0.0}
        parent: Dict[Cell, Cell] = {}
        closed = set()
        counter = 0
        open_heap = [(weight * h(start, goal), 0.0, counter, start)]
        expanded = 0

        while open_heap:
            _, _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            expanded += 1
            if current == goal:
                return self._result(parent, start, goal, g[goal], expanded)
            if self.max_expansions is not None and expanded >= self.max_expansions:
                break

            for dc, dr, step in moves:
                nxt = (current[0] + dc, current[1] + dr)
                if nxt in closed or not self._can_enter(pgrid, current, nxt):
                    continue
                if dc and dr and not self._corner_free(pgrid, current, dc, dr):
                    continue
                cost = step * (self.unknown_cost if pgrid.is_unknown(nxt) else 1.0)
                new_g = g[current] + cost
                if new_g < g.get(nxt, math.inf):
                    g[nxt] = new_g
                    parent[nxt] = current
                    h_value = h(nxt, goal)
                    counter += 1
                    heapq.heappush(open_heap, (new_g + weight * h_value, h_value, counter, nxt))

        return PlanResult(False, expanded=expanded, message="шлях до цілі не знайдено")

    @staticmethod
    def _can_enter(pgrid: PlanningGrid, current: Cell, nxt: Cell) -> bool:
        if not pgrid.is_blocked(nxt):
            return True
        # Дрон може опинитися в зоні відступу (зупинка перед новою перешкодою).
        # Тоді дозволено рухатися лише геть від перешкод, щоб вибратися з цієї зони.
        return (pgrid.is_blocked(current) and not pgrid.is_obstacle(nxt)
                and pgrid.clearance_at(nxt) > pgrid.clearance_at(current))

    @staticmethod
    def _corner_free(pgrid: PlanningGrid, current: Cell, dc: int, dr: int) -> bool:
        """Діагональ заборонена крізь кут перешкоди (розділ 8.2)."""
        side_a = (current[0] + dc, current[1])
        side_b = (current[0], current[1] + dr)
        if pgrid.is_blocked(current):
            return not pgrid.is_obstacle(side_a) and not pgrid.is_obstacle(side_b)
        return not pgrid.is_blocked(side_a) and not pgrid.is_blocked(side_b)

    @staticmethod
    def _result(parent: Dict[Cell, Cell], start: Cell, goal: Cell,
                cost: float, expanded: int) -> PlanResult:
        cells = [goal]
        while cells[-1] != start:
            cells.append(parent[cells[-1]])
        cells.reverse()
        diagonal_moves = sum(1 for a, b in zip(cells, cells[1:])
                             if a[0] != b[0] and a[1] != b[1])
        straight_moves = len(cells) - 1 - diagonal_moves
        return PlanResult(True, tuple(cells), cost, expanded,
                          straight_moves, diagonal_moves, "шлях знайдено")


# Таблиця 10 методички (Додаток В)
PRESETS: Dict[str, dict] = {
    "A": dict(name="astar", heuristic="manhattan", connectivity=4, weight=1.0),
    "B": dict(name="astar", heuristic="diagonal", connectivity=8, weight=1.0),
    "C": dict(name="weighted_astar", heuristic="diagonal", connectivity=8, weight=1.5),
    "D": dict(name="dijkstra", heuristic="none", connectivity=8, weight=1.0),
}


def create_planner(preset: str, **overrides) -> BestFirstPlanner:
    """Створити планувальник за кодом алгоритму з Додатку В (A, B, C, D)."""
    if preset not in PRESETS:
        raise ValueError(f"невідомий алгоритм {preset!r}, доступні: {sorted(PRESETS)}")
    params = dict(PRESETS[preset])
    params.update(overrides)
    return BestFirstPlanner(**params)
