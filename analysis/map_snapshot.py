"""Знімок поточної карти /map з контрольними точками маршруту і зоною безпечного відступу.

Запуск у контейнері (симуляція і SLAM мають працювати):
    python3 /workspace/analysis/map_snapshot.py --out /workspace/results/map.png [--plan]
--plan — ще й побудувати маршрут через усі точки алгоритмом варіанта (C) на цій карті:
сирий шлях пошуку по клітинах і шлях після згладжування.
"""
import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ros_ws", "src", "uav_mission"))
from uav_mission.core.grid import GridMap, build_planning_grid, expand_to_include  # noqa: E402
from uav_mission.core.planners import create_planner  # noqa: E402
from uav_mission.core.smoothing import smooth_path  # noqa: E402
from uav_mission.core.route import parse_offsets, to_absolute  # noqa: E402

R12 = [5.8, -1.1, 8.2, -0.1, 7.0, 1.4, 5.2, 0.5, 4.0, -0.4]


def wait_for_map(timeout: float) -> OccupancyGrid:
    rclpy.init()
    node = rclpy.create_node("map_snapshot")
    received = []
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, "/map", received.append, qos)
    end = node.get_clock().now().nanoseconds + timeout * 1e9
    while not received and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()
    if not received:
        raise SystemExit("карта /map не надійшла")
    return received[0]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="/workspace/results/map.png")
    parser.add_argument("--margin", type=float, default=0.6)
    parser.add_argument("--sign", type=float, default=-1.0)
    parser.add_argument("--plan", action="store_true", help="побудувати маршрут алгоритмом C")
    parser.add_argument("--algorithm", default="C")
    parser.add_argument("--crop", action="store_true", help="лише область маршруту")
    args = parser.parse_args()

    msg = wait_for_map(15.0)
    info = msg.info
    grid = GridMap(info.width, info.height, info.resolution,
                   info.origin.position.x, info.origin.position.y, tuple(msg.data))
    pgrid = build_planning_grid(grid, args.margin)
    points = to_absolute(parse_offsets(R12), (0.0, 0.0), args.sign)

    # чорне — перешкода, жовте — зона безпечного відступу, сіре — невідомо, біле — вільно
    image = []
    for row in range(grid.height):
        line = []
        for col in range(grid.width):
            idx = row * grid.width + col
            if pgrid.obstacle[idx]:
                line.append((0.1, 0.1, 0.1))
            elif pgrid.blocked[idx]:
                line.append((0.99, 0.85, 0.45))
            elif pgrid.unknown[idx]:
                line.append((0.78, 0.78, 0.78))
            else:
                line.append((1.0, 1.0, 1.0))
        image.append(line)

    extent = [grid.origin_x, grid.origin_x + grid.width * grid.resolution,
              grid.origin_y, grid.origin_y + grid.height * grid.resolution]
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.imshow(image, origin="lower", extent=extent)
    xs, ys = zip(*points)
    if args.plan:
        plan_route(ax, grid, points, args)
    else:
        ax.plot([0.0, *xs], [0.0, *ys], "--", color="tab:blue", lw=1)
    ax.plot(0.0, 0.0, "o", color="tab:green", label="старт")
    if args.crop:
        ax.set_xlim(min(xs) - 1.5, 1.0)
        ax.set_ylim(min(ys) - 1.5, max(ys) + 1.5)
    for i, (x, y) in enumerate(points, 1):
        cell = grid.world_to_cell(x, y)
        bad = pgrid.is_blocked(cell)
        ax.plot(x, y, "x" if bad else "o", color="tab:red" if bad else "tab:blue", ms=9)
        label = f"P{i}" if args.plan else f"P{i} ({pgrid.clearance_at(cell):.2f} м)"
        ax.annotate(label, (x, y),
                    textcoords="offset points", xytext=(6, 6))
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title(f"Карта SLAM, маршрут R12, безпечний відступ {args.margin} м"
                 + (f", алгоритм {args.algorithm}" if args.plan else ""))
    ax.legend(loc="upper right")
    ax.set_aspect("equal")
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    fig.savefig(args.out, dpi=120, bbox_inches="tight")
    for i, (x, y) in enumerate(points, 1):
        cell = grid.world_to_cell(x, y)
        print(f"P{i} ({x:.1f}, {y:.1f}): відстань до стіни {pgrid.clearance_at(cell):.2f} м, "
              f"{'ЗАБЛОКОВАНА' if pgrid.is_blocked(cell) else 'вільна'}"
              f"{', невідома' if pgrid.is_unknown(cell) else ''}")
    print(f"Збережено {args.out}")


def plan_route(ax, grid, points, args) -> None:
    """Шлях через усі точки по черзі, як його будує planner_node (без шару скану)."""
    planner = create_planner(args.algorithm)
    position = (0.0, 0.0)
    for i, target in enumerate(points, 1):
        g = expand_to_include(grid, [position, target], 1.0)
        pg = build_planning_grid(g, args.margin)
        result = planner.plan(pg, g.world_to_cell(*position), g.world_to_cell(*target))
        if not result.success:
            print(f"P{i}: {result.message}")
            position = target
            continue
        vertices, _ = smooth_path(pg, result.cells)
        raw = [g.cell_to_world(c) for c in result.cells]
        smooth = [g.cell_to_world(c) for c in vertices]
        smooth[0], smooth[-1] = position, target
        ax.plot(*zip(*raw), "-", color="tab:orange", lw=1.2,
                label="пошук по клітинах" if i == 1 else None)
        ax.plot(*zip(*smooth), "-", color="tab:blue", lw=2.2,
                label="шлях після згладжування" if i == 1 else None)
        print(f"P{i}: {result.expanded} клітин, {len(result.cells)} клітин шляху, "
              f"{len(smooth)} вершин після згладжування")
        position = target


if __name__ == "__main__":
    main()
