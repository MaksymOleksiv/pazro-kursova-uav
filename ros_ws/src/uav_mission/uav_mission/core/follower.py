"""Розрахунок команди швидкості для руху за шляхом (розділ 8.3)."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .grid import Point


@dataclass(frozen=True)
class FollowerParams:
    max_speed: float = 0.8  # базова гранична швидкість варіанта, м/с
    min_speed: float = 0.1  # щоб дрон не «завис» за кілька сантиметрів від точки
    gain: float = 0.8  # v = gain · d, 1/с
    switch_radius: float = 0.3  # перехід до наступної вершини шляху, м

    def __post_init__(self) -> None:
        if not 0 < self.min_speed <= self.max_speed:
            raise ValueError("має виконуватися 0 < min_speed <= max_speed")
        if self.gain <= 0 or self.switch_radius <= 0:
            raise ValueError("gain і switch_radius мають бути додатними")


def speed_for_distance(distance: float, params: FollowerParams) -> float:
    """Швидкість зменшується біля точки, але не більша за граничну."""
    return min(params.max_speed, max(params.min_speed, params.gain * distance))


class PathFollower:
    """Веде дрон по вершинах шляху. Остання вершина — контрольна точка."""

    def __init__(self, params: FollowerParams) -> None:
        self.params = params
        self._path: List[Point] = []
        self._index = 0

    def set_path(self, points: Sequence[Point]) -> None:
        if not points:
            raise ValueError("шлях порожній")
        self._path = list(points)
        # Перша вершина — положення дрона на момент планування, до неї не летимо
        self._index = 1 if len(self._path) > 1 else 0

    def clear(self) -> None:
        self._path = []
        self._index = 0

    @property
    def has_path(self) -> bool:
        return bool(self._path)

    @property
    def remaining(self) -> List[Point]:
        return self._path[self._index:]

    def step(self, position: Point) -> Tuple[float, float]:
        """Команда швидкості (vx, vy) у системі карти для поточного положення."""
        if not self._path:
            return 0.0, 0.0
        last = len(self._path) - 1
        while self._index < last and _dist(position, self._path[self._index]) <= \
                self.params.switch_radius:
            self._index += 1
        target = self._path[self._index]
        distance = _dist(position, target)
        if distance < 1e-6:
            return 0.0, 0.0
        speed = speed_for_distance(distance, self.params)
        return (speed * (target[0] - position[0]) / distance,
                speed * (target[1] - position[1]) / distance)


def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])
