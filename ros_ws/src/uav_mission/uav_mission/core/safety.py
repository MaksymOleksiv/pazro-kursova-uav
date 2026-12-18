"""Контроль свіжості даних і відстані до перешкод за LiDAR (FR-10, FR-12)."""
from __future__ import annotations

import math
from typing import Dict, List, Sequence


class DataWatchdog:
    """Стежить, щоб критичні дані (одометрія, LiDAR, карта) надходили вчасно."""

    def __init__(self, timeouts: Dict[str, float]) -> None:
        if any(t <= 0 for t in timeouts.values()):
            raise ValueError("тайм-аути мають бути додатними")
        self._timeouts = dict(timeouts)
        self._last: Dict[str, float] = {}

    def update(self, name: str, now: float) -> None:
        if name not in self._timeouts:
            raise KeyError(f"невідоме джерело даних {name!r}")
        self._last[name] = now

    def stale(self, now: float) -> List[str]:
        """Джерела, від яких ще нічого не було або дані застаріли."""
        return [name for name, timeout in self._timeouts.items()
                if name not in self._last or now - self._last[name] > timeout]


def min_range_in_sector(ranges: Sequence[float], angle_min: float, angle_increment: float,
                        center: float, half_width: float,
                        range_min: float, range_max: float) -> float:
    """Найменша коректна відстань LiDAR у секторі center ± half_width (рад).

    Значення поза [range_min, range_max], inf і nan відкидаються.
    Повертає inf, якщо в секторі немає коректних вимірювань.
    """
    best = math.inf
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max) or math.isnan(r):
            continue
        angle = angle_min + i * angle_increment
        diff = abs((angle - center + math.pi) % (2 * math.pi) - math.pi)
        if diff <= half_width and r < best:
            best = r
    return best


def min_valid_range(ranges: Sequence[float], range_min: float, range_max: float) -> float:
    """Найменше коректне значення LiDAR (показник «мінімальна відстань»)."""
    valid = [r for r in ranges if range_min <= r <= range_max and not math.isnan(r)]
    return min(valid) if valid else math.inf
