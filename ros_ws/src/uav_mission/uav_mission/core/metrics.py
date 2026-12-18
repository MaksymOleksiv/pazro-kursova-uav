"""Показники роботи системи (таблиця 7 методички)."""
from __future__ import annotations

import math
from typing import Optional, Sequence

from .grid import Point


def path_length(points: Sequence[Point]) -> float:
    """Сума довжин сегментів шляху, м."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def count_turns(points: Sequence[Point], min_angle_deg: float = 1.0) -> int:
    """Кількість змін напрямку між послідовними сегментами."""
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        diff = abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(diff) >= min_angle_deg:
            turns += 1
    return turns


class DistanceAccumulator:
    """Фактично пройдена відстань за одометрією.

    Дрібні зміщення (шум зависання) не додаються, щоб не завищувати довжину.
    """

    def __init__(self, min_step: float = 0.01) -> None:
        self.min_step = min_step
        self.total = 0.0
        self._last: Optional[Point] = None

    def update(self, position: Point) -> float:
        if self._last is None:
            self._last = position
            return self.total
        step = math.hypot(position[0] - self._last[0], position[1] - self._last[1])
        if step >= self.min_step:
            self.total += step
            self._last = position
        return self.total


class RunSummary:
    """Підсумок одного запуску місії: усі показники таблиці 7 і розділу 9."""

    def __init__(self, **params) -> None:
        self.params = dict(params)
        self.plans = 0
        self.replans = 0
        self.failed_plans = 0
        self.planning_ms_total = 0.0
        self.expanded_total = 0
        self.planned_length = 0.0
        self.straight_moves = 0
        self.diagonal_moves = 0
        self.turns = 0
        self.point_errors: list = []
        self.events: list = []
        self.min_obstacle_distance = math.inf
        self.traveled = DistanceAccumulator()
        self.started_at: Optional[float] = None
        self.finished_at: Optional[float] = None
        self.success = False
        self.failure_reason = ""

    def add_plan(self, info: dict, initial: bool) -> None:
        """info — JSON з /mission/plan_info. initial: перший шлях до цієї точки."""
        self.plans += 1
        self.planning_ms_total += float(info.get("planning_ms", 0.0))
        self.expanded_total += int(info.get("expanded", 0))
        if not info.get("success", False):
            self.failed_plans += 1
            return
        if info.get("reason") == "replan":
            self.replans += 1
        if initial:
            self.planned_length += float(info.get("length_m", 0.0))
            self.straight_moves += int(info.get("straight_moves", 0))
            self.diagonal_moves += int(info.get("diagonal_moves", 0))
            self.turns += int(info.get("turns", 0))

    def add_obstacle_distance(self, distance: float) -> None:
        self.min_obstacle_distance = min(self.min_obstacle_distance, distance)

    def to_dict(self) -> dict:
        duration = (self.finished_at - self.started_at
                    if self.started_at is not None and self.finished_at is not None else None)
        errors = self.point_errors
        return {
            **self.params,
            "success": self.success,
            "failure_reason": self.failure_reason,
            "points_reached": len(errors),
            "planned_length_m": round(self.planned_length, 3),
            "traveled_m": round(self.traveled.total, 3),
            "plans": self.plans,
            "replans": self.replans,
            "failed_plans": self.failed_plans,
            "planning_ms_total": round(self.planning_ms_total, 1),
            "planning_ms_mean": round(self.planning_ms_total / self.plans, 1) if self.plans else None,
            "expanded_total": self.expanded_total,
            "straight_moves": self.straight_moves,
            "diagonal_moves": self.diagonal_moves,
            "turns": self.turns,
            "mission_time_s": round(duration, 2) if duration is not None else None,
            "min_obstacle_distance_m": (round(self.min_obstacle_distance, 3)
                                        if math.isfinite(self.min_obstacle_distance) else None),
            "point_errors_m": [round(e, 3) for e in errors],
            "point_error_mean_m": round(sum(errors) / len(errors), 3) if errors else None,
            "point_error_max_m": round(max(errors), 3) if errors else None,
        }
