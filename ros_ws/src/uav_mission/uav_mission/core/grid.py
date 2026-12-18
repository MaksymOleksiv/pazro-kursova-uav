"""Карта зайнятості, перетворення координат і розширення перешкод.

Модуль не залежить від ROS: карта з nav_msgs/OccupancyGrid перетворюється на
GridMap у вузлі, а тут уся логіка, яку можна перевірити модульними тестами.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Iterable, Sequence, Tuple

Cell = Tuple[int, int]  # (col, row)
Point = Tuple[float, float]  # (x, y) у метрах

FREE = 0
OCCUPIED = 100
UNKNOWN = -1

_NEIGHBORS_8 = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass(frozen=True)
class GridMap:
    """Двовимірна карта у форматі nav_msgs/OccupancyGrid (рядки знизу вгору)."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: Tuple[int, ...]

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("розмір карти має бути додатним")
        if self.resolution <= 0:
            raise ValueError("розмір клітини має бути додатним")
        if len(self.data) != self.width * self.height:
            raise ValueError(
                f"довжина data {len(self.data)} не дорівнює width*height "
                f"{self.width * self.height}")

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Формули (5)–(6) методички: col = floor((x - origin_x) / resolution)."""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return col, row

    def cell_to_world(self, cell: Cell) -> Point:
        """Координати центру клітини."""
        col, row = cell
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def in_bounds(self, cell: Cell) -> bool:
        col, row = cell
        return 0 <= col < self.width and 0 <= row < self.height

    def index(self, cell: Cell) -> int:
        col, row = cell
        return row * self.width + col

    def value(self, cell: Cell) -> int:
        return self.data[self.index(cell)]


def expand_to_include(grid: GridMap, points: Iterable[Point], margin: float) -> GridMap:
    """Розширити карту невідомими клітинами, щоб точки (з запасом margin) були всередині.

    SLAM будує карту лише там, куди дістав LiDAR, а контрольна точка може лежати
    далі. Методичка дозволяє планувати через невідомі клітини з підвищеною вартістю.
    """
    res = grid.resolution
    min_x, min_y = grid.origin_x, grid.origin_y
    max_x = min_x + grid.width * res
    max_y = min_y + grid.height * res
    for x, y in points:
        min_x, min_y = min(min_x, x - margin), min(min_y, y - margin)
        max_x, max_y = max(max_x, x + margin), max(max_y, y + margin)

    # Зсув цілим числом клітин, щоб старі клітини лягли точно на нову сітку
    pad_left = max(0, math.ceil((grid.origin_x - min_x) / res - 1e-9))
    pad_bottom = max(0, math.ceil((grid.origin_y - min_y) / res - 1e-9))
    old_max_x = grid.origin_x + grid.width * res
    old_max_y = grid.origin_y + grid.height * res
    pad_right = max(0, math.ceil((max_x - old_max_x) / res - 1e-9))
    pad_top = max(0, math.ceil((max_y - old_max_y) / res - 1e-9))
    if not (pad_left or pad_bottom or pad_right or pad_top):
        return grid

    width = grid.width + pad_left + pad_right
    height = grid.height + pad_bottom + pad_top
    data = [UNKNOWN] * (width * height)
    for row in range(grid.height):
        src = row * grid.width
        dst = (row + pad_bottom) * width + pad_left
        data[dst:dst + grid.width] = grid.data[src:src + grid.width]
    return GridMap(width, height, res,
                   grid.origin_x - pad_left * res, grid.origin_y - pad_bottom * res,
                   tuple(data))


@dataclass(frozen=True)
class PlanningGrid:
    """Карта, підготовлена для планування: перешкоди розширені на безпечний відступ."""

    grid: GridMap
    safety_margin: float
    obstacle: Tuple[bool, ...]  # клітина зайнята за даними карти
    blocked: Tuple[bool, ...]  # зайнята або ближче за безпечний відступ
    unknown: Tuple[bool, ...]
    clearance: Tuple[float, ...]  # відстань від центру клітини до краю найближчої перешкоди, м

    def is_obstacle(self, cell: Cell) -> bool:
        return not self.grid.in_bounds(cell) or self.obstacle[self.grid.index(cell)]

    def is_blocked(self, cell: Cell) -> bool:
        return not self.grid.in_bounds(cell) or self.blocked[self.grid.index(cell)]

    def is_unknown(self, cell: Cell) -> bool:
        return self.grid.in_bounds(cell) and self.unknown[self.grid.index(cell)]

    def clearance_at(self, cell: Cell) -> float:
        if not self.grid.in_bounds(cell):
            return 0.0
        return self.clearance[self.grid.index(cell)]


def compute_clearance(grid: GridMap, obstacle: Sequence[bool]) -> Tuple[float, ...]:
    """Відстань від центру кожної клітини до краю найближчої зайнятої клітини, м.

    Хвильове поширення (brushfire) від усіх перешкод одночасно: кожна клітина
    запам'ятовує найближчу перешкоду, тому відстань евклідова, а не по сходинках.
    Від відстані між центрами віднімається пів клітини: поверхня перешкоди може
    лежати на краю клітини, і без поправки фактичний відступ був би меншим за заданий.
    """
    width, height = grid.width, grid.height
    nearest: list = [None] * (width * height)
    dist2 = [math.inf] * (width * height)
    queue: deque = deque()
    for idx, occ in enumerate(obstacle):
        if occ:
            nearest[idx] = (idx % width, idx // width)
            dist2[idx] = 0
            queue.append(idx)

    while queue:
        idx = queue.popleft()
        src_col, src_row = nearest[idx]
        col, row = idx % width, idx // width
        for dc, dr in _NEIGHBORS_8:
            ncol, nrow = col + dc, row + dr
            if not (0 <= ncol < width and 0 <= nrow < height):
                continue
            nidx = nrow * width + ncol
            d2 = (ncol - src_col) ** 2 + (nrow - src_row) ** 2
            if d2 < dist2[nidx]:
                dist2[nidx] = d2
                nearest[nidx] = (src_col, src_row)
                queue.append(nidx)

    res = grid.resolution
    return tuple(0.0 if d == 0 else max(0.0, (math.sqrt(d) - 0.5) * res) for d in dist2)


def build_planning_grid(grid: GridMap, safety_margin: float,
                        occupied_threshold: int = 50) -> PlanningGrid:
    """Розширити зайняті клітини на безпечний відступ (розділ 8.2 методички)."""
    if safety_margin < 0:
        raise ValueError("безпечний відступ не може бути від'ємним")
    obstacle = tuple(v >= occupied_threshold for v in grid.data)
    unknown = tuple(v < 0 for v in grid.data)
    clearance = compute_clearance(grid, obstacle)
    # Невелика похибка, щоб відстань рівно на межі відступу не блокувалась через округлення
    blocked = tuple(occ or c < safety_margin - 1e-9 for occ, c in zip(obstacle, clearance))
    return PlanningGrid(grid, safety_margin, obstacle, blocked, unknown, clearance)


def scan_endpoints(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float,
                   sensor_x: float, sensor_y: float, sensor_yaw: float,
                   max_range: float = math.inf) -> list:
    """Точки, у які влучили промені LiDAR, у системі карти.

    Промені без відбиття (inf, nan, поза [range_min, range_max]) і далі за
    max_range відкидаються.
    """
    limit = min(range_max, max_range)
    points = []
    for i, r in enumerate(ranges):
        if math.isnan(r) or not (range_min <= r <= limit) or r >= range_max:
            continue
        angle = sensor_yaw + angle_min + i * angle_increment
        points.append((sensor_x + r * math.cos(angle), sensor_y + r * math.sin(angle)))
    return points


def with_occupied_points(grid: GridMap, points: Iterable[Point]) -> GridMap:
    """Позначити клітини з точками як зайняті (шар поточного скану поверх карти SLAM).

    SLAM оновлює карту лише під час руху, тому перешкода, яку дрон бачить зараз,
    може ще бути відсутня на /map. Точки поза картою ігноруються.
    """
    data = None
    for x, y in points:
        cell = grid.world_to_cell(x, y)
        if not grid.in_bounds(cell):
            continue
        idx = grid.index(cell)
        if grid.data[idx] != OCCUPIED:
            if data is None:
                data = list(grid.data)
            data[idx] = OCCUPIED
    if data is None:
        return grid
    return GridMap(grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y,
                   tuple(data))
