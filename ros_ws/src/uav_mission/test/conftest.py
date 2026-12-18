"""Спільні допоміжні функції тестів: карта задається текстом."""
import os
import sys

import pytest

# Тести ядра запускаються і без colcon build (наприклад, на macOS без ROS)
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from uav_mission.core.grid import GridMap, OCCUPIED, UNKNOWN, FREE  # noqa: E402

_SYMBOLS = {".": FREE, "#": OCCUPIED, "?": UNKNOWN}


def grid_from_text(text: str, resolution: float = 0.1,
                   origin=(0.0, 0.0)) -> GridMap:
    """'.' вільна, '#' зайнята, '?' невідома. Верхній рядок тексту — найбільший row."""
    lines = [line.strip() for line in text.strip().splitlines()]
    width = len(lines[0])
    assert all(len(line) == width for line in lines), "рядки різної довжини"
    data = []
    for line in reversed(lines):
        data.extend(_SYMBOLS[ch] for ch in line)
    return GridMap(width, len(lines), resolution, origin[0], origin[1], tuple(data))


def empty_grid(width: int, height: int, resolution: float = 0.1) -> GridMap:
    return GridMap(width, height, resolution, 0.0, 0.0, tuple([FREE] * (width * height)))


@pytest.fixture
def text_grid():
    return grid_from_text
