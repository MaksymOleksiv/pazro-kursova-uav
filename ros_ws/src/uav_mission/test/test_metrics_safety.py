import math

import pytest

from uav_mission.core.metrics import DistanceAccumulator, count_turns, path_length
from uav_mission.core.safety import DataWatchdog, min_range_in_sector, min_valid_range


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 6)]) == pytest.approx(7.0)
    assert path_length([(1, 1)]) == 0.0


def test_count_turns():
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]) == 2
    assert count_turns([(0, 0), (1, 0)]) == 0


def test_distance_accumulator_ignores_hover_noise():
    acc = DistanceAccumulator(min_step=0.01)
    acc.update((0.0, 0.0))
    for _ in range(100):
        acc.update((0.001, 0.0))
    assert acc.total == 0.0
    acc.update((1.0, 0.0))
    acc.update((1.0, 1.0))
    assert acc.total == pytest.approx(2.0)


def test_watchdog_reports_missing_and_stale_sources():
    dog = DataWatchdog({"odom": 0.5, "scan": 1.0})
    assert set(dog.stale(0.0)) == {"odom", "scan"}
    dog.update("odom", 1.0)
    dog.update("scan", 1.0)
    assert dog.stale(1.4) == []
    assert dog.stale(1.6) == ["odom"]
    with pytest.raises(KeyError):
        dog.update("map", 1.0)
    with pytest.raises(ValueError):
        DataWatchdog({"odom": 0.0})


def test_min_range_in_sector_skips_invalid_values():
    # 8 променів через 45°, починаючи з -180°
    ranges = [5.0, 0.01, math.inf, 3.0, 2.0, 1.5, float("nan"), 0.7]
    angle_min = -math.pi
    inc = math.pi / 4
    # сектор уперед (0 рад) ± 50°: промені -45°, 0°, 45° → 3.0, 2.0, 1.5
    assert min_range_in_sector(ranges, angle_min, inc, 0.0, math.radians(50),
                               0.1, 10.0) == pytest.approx(1.5)
    # сектор навколо 180° захоплює -180° і 135°: 5.0 і 0.7
    assert min_range_in_sector(ranges, angle_min, inc, math.pi, math.radians(50),
                               0.1, 10.0) == pytest.approx(0.7)
    assert math.isinf(min_range_in_sector([], 0.0, 0.1, 0.0, 1.0, 0.1, 10.0))


def test_min_valid_range():
    assert min_valid_range([0.05, 2.0, math.inf, 1.2], 0.1, 10.0) == pytest.approx(1.2)
    assert math.isinf(min_valid_range([math.inf], 0.1, 10.0))


def test_run_summary_collects_metrics():
    from uav_mission.core.metrics import RunSummary
    summary = RunSummary(tolerance=0.2, scenario="T2")
    summary.add_plan({"success": True, "reason": "goal", "planning_ms": 100.0, "expanded": 50,
                      "length_m": 5.0, "straight_moves": 10, "diagonal_moves": 3, "turns": 1},
                     initial=True)
    summary.add_plan({"success": True, "reason": "replan", "planning_ms": 50.0, "expanded": 30,
                      "length_m": 4.0, "straight_moves": 8, "diagonal_moves": 2, "turns": 2},
                     initial=False)
    summary.add_plan({"success": False, "reason": "goal", "planning_ms": 10.0, "expanded": 5},
                     initial=True)
    summary.add_obstacle_distance(2.0)
    summary.add_obstacle_distance(1.2)
    summary.traveled.update((0.0, 0.0))
    summary.traveled.update((3.0, 4.0))
    summary.point_errors = [0.1, 0.2]
    summary.started_at, summary.finished_at = 10.0, 70.5
    summary.success = True
    d = summary.to_dict()
    assert d["scenario"] == "T2" and d["tolerance"] == 0.2
    assert d["plans"] == 3 and d["replans"] == 1 and d["failed_plans"] == 1
    assert d["planned_length_m"] == 5.0 and d["straight_moves"] == 10 and d["turns"] == 1
    assert d["planning_ms_total"] == 160.0 and d["planning_ms_mean"] == pytest.approx(53.3)
    assert d["expanded_total"] == 85
    assert d["traveled_m"] == 5.0 and d["mission_time_s"] == 60.5
    assert d["min_obstacle_distance_m"] == 1.2
    assert d["point_error_mean_m"] == pytest.approx(0.15) and d["point_error_max_m"] == 0.2


def test_empty_run_summary():
    from uav_mission.core.metrics import RunSummary
    d = RunSummary().to_dict()
    assert d["mission_time_s"] is None and d["min_obstacle_distance_m"] is None
    assert d["planning_ms_mean"] is None and d["point_error_mean_m"] is None
    assert not d["success"]
