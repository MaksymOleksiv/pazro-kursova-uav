"""Маршрут із контрольних точок і перевірка їх досягнення."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

from .grid import Point


def parse_offsets(flat: Sequence[float]) -> List[Point]:
    """[dx1, dy1, dx2, dy2, ...] з параметра ROS 2 → список точок."""
    if len(flat) % 2 != 0:
        raise ValueError("маршрут має містити парну кількість чисел (пари dx, dy)")
    points = [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
    if len(points) < 4:
        raise ValueError("маршрут має містити щонайменше чотири контрольні точки (FR-4)")
    return points


def to_absolute(offsets: Sequence[Point], origin: Point, sign: float = 1.0) -> List[Point]:
    """Зміщення відносно початкового положення дрона → координати в системі карти.

    sign = +1: x = x0 + Δx; sign = -1: x = x0 − Δx, як у формулах (3)–(4)
    методички. Знак винесено в параметр, бо від нього залежить, у який бік від
    старту лежить маршрут у світі симуляції.
    """
    if sign not in (1.0, -1.0):
        raise ValueError("знак має бути +1 або -1")
    x0, y0 = origin
    return [(x0 + sign * dx, y0 + sign * dy) for dx, dy in offsets]


def point_error(actual: Point, target: Point) -> float:
    """Формула (8): відстань між заданою і фактичною позиціями."""
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


def is_reached(actual: Point, target: Point, tolerance: float) -> bool:
    if tolerance <= 0:
        raise ValueError("допустима похибка має бути додатною")
    return point_error(actual, target) <= tolerance


@dataclass
class WaypointSequence:
    """Послідовність контрольних точок і номер поточної цілі."""

    targets: List[Point]
    index: int = 0
    errors: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.targets:
            raise ValueError("маршрут порожній")

    @property
    def finished(self) -> bool:
        return self.index >= len(self.targets)

    @property
    def current(self) -> Optional[Point]:
        return None if self.finished else self.targets[self.index]

    def mark_reached(self, actual: Point) -> float:
        """Зафіксувати досягнення поточної точки і перейти до наступної."""
        if self.finished:
            raise RuntimeError("усі точки вже досягнуто")
        error = point_error(actual, self.targets[self.index])
        self.errors.append(error)
        self.index += 1
        return error
