"""Перевірка світу Gazebo: стіни, зона безпечного відступу і маршрут.

Стіни беруться з SDF, далі будується точна карта зайнятості і для кожної
контрольної точки рахується відстань до найближчої стіни.
    python3 analysis/world_check.py --out results/world_check.png
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "ros_ws", "src", "uav_mission"))
from uav_mission.core.grid import GridMap, build_planning_grid  # noqa: E402
from uav_mission.core.planners import create_planner  # noqa: E402
from uav_mission.core.route import parse_offsets, to_absolute  # noqa: E402
from uav_mission.core.smoothing import smooth_path  # noqa: E402

DEFAULT_WORLD = os.path.join(ROOT, "ros_ws", "src", "uav_mission", "worlds", "course_maze.sdf")
R12 = [5.8, -1.1, 8.2, -0.1, 7.0, 1.4, 5.2, 0.5, 4.0, -0.4]


def wall_boxes(world_file):
    """Прямокутники стін (xmin, xmax, ymin, ymax) у системі світу."""
    boxes = []
    for model in ET.parse(world_file).getroot().iter("model"):
        mx, my, myaw = read_pose(model.find("pose"))
        for link in model.iter("link"):
            col = link.find("collision")
            if col is None or col.find(".//box") is None:
                continue
            lx, ly, lyaw = read_pose(link.find("pose"))
            cx_l, cy_l, _ = read_pose(col.find("pose"))
            sx, sy, _ = map(float, col.find(".//box/size").text.split())
            # центр колізії: модель ∘ ланка ∘ колізія
            px = lx + cx_l * math.cos(lyaw) - cy_l * math.sin(lyaw)
            py = ly + cx_l * math.sin(lyaw) + cy_l * math.cos(lyaw)
            cx = mx + px * math.cos(myaw) - py * math.sin(myaw)
            cy = my + px * math.sin(myaw) + py * math.cos(myaw)
            yaw = myaw + lyaw
            hx = abs(sx / 2 * math.cos(yaw)) + abs(sy / 2 * math.sin(yaw))
            hy = abs(sx / 2 * math.sin(yaw)) + abs(sy / 2 * math.cos(yaw))
            boxes.append((cx - hx, cx + hx, cy - hy, cy + hy))
    return boxes


def read_pose(pose_el):
    """(x, y, yaw у радіанах) з елемента <pose>; атрибут degrees="true" — кути в градусах."""
    if pose_el is None or not pose_el.text:
        return 0.0, 0.0, 0.0
    v = [float(x) for x in pose_el.text.split()]
    yaw = math.radians(v[5]) if pose_el.get("degrees") == "true" else v[5]
    return v[0], v[1], yaw


def rasterize(boxes, resolution=0.05, extent=(-10.5, 10.5, -10.5, 10.5)):
    x0, x1, y0, y1 = extent
    width = int(round((x1 - x0) / resolution))
    height = int(round((y1 - y0) / resolution))
    data = [0] * (width * height)
    for bx0, bx1, by0, by1 in boxes:
        c0 = max(0, math.floor((bx0 - x0) / resolution))
        c1 = min(width - 1, math.floor((bx1 - x0) / resolution))
        r0 = max(0, math.floor((by0 - y0) / resolution))
        r1 = min(height - 1, math.floor((by1 - y0) / resolution))
        for row in range(r0, r1 + 1):
            for col in range(c0, c1 + 1):
                data[row * width + col] = 100
    return GridMap(width, height, resolution, x0, y0, tuple(data))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", default=DEFAULT_WORLD)
    parser.add_argument("--margin", type=float, default=0.6)
    parser.add_argument("--sign", type=float, default=-1.0)
    parser.add_argument("--out", default=os.path.join(ROOT, "results", "world_check.png"))
    args = parser.parse_args()

    boxes = wall_boxes(args.world)
    grid = rasterize(boxes)
    pgrid = build_planning_grid(grid, args.margin)
    points = to_absolute(parse_offsets(R12), (0.0, 0.0), args.sign)

    fig, ax = plt.subplots(figsize=(10, 9))
    for bx0, bx1, by0, by1 in boxes:
        m = args.margin
        ax.add_patch(Rectangle((bx0 - m, by0 - m), bx1 - bx0 + 2 * m, by1 - by0 + 2 * m,
                               color="orange", alpha=0.3, lw=0))
        ax.add_patch(Rectangle((bx0, by0), bx1 - bx0, by1 - by0, color="black"))

    # Еталонний шлях за ідеальною картою: показує, що маршрут прохідний
    planner = create_planner("C")
    position = (0.0, 0.0)
    ok = True
    for i, target in enumerate(points, 1):
        start, goal = grid.world_to_cell(*position), grid.world_to_cell(*target)
        clearance = pgrid.clearance_at(goal)
        result = planner.plan(pgrid, start, goal)
        status = "шлях знайдено" if result.success else result.message
        print(f"P{i} {target}: до стіни {clearance:.2f} м — {status}")
        ok = ok and result.success
        if result.success:
            vertices, _ = smooth_path(pgrid, result.cells)
            xy = [grid.cell_to_world(c) for c in vertices]
            ax.plot(*zip(*xy), "-", color="tab:blue", lw=1.5)
        ax.plot(*target, "o" if result.success else "x", ms=9,
                color="tab:blue" if result.success else "tab:red")
        ax.annotate(f"P{i}", target, textcoords="offset points", xytext=(5, 5))
        position = target
    ax.plot(0, 0, "s", color="tab:green", ms=10, label="старт дрона (0, 0)")
    ax.set_xlim(-10.5, 10.5)
    ax.set_ylim(-10.5, 10.5)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title(f"{os.path.basename(args.world)}: стіни, відступ {args.margin} м, маршрут R12")
    ax.legend(loc="lower left")
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    fig.savefig(args.out, dpi=110, bbox_inches="tight")
    print(("усі точки досяжні" if ok else "Є НЕДОСЯЖНІ ТОЧКИ") + f", збережено {args.out}")


if __name__ == "__main__":
    main()
