"""Графік одного запуску: фактична траєкторія, контрольні точки і зони допуску.

    python3 analysis/plot_run.py results/runs/T2_base
Зберігає trajectory.png у тому ж каталозі.
"""
import csv
import json
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402


def read_targets(events_path):
    with open(events_path) as f:
        for row in csv.DictReader(f):
            if row["event"] == "ready":
                return [(float(x), float(y))
                        for x, y in re.findall(r"\((-?[\d.]+), (-?[\d.]+)\)", row["detail"])][1:]
    return []


def main():
    run_dir = sys.argv[1]
    with open(os.path.join(run_dir, "summary.json")) as f:
        summary = json.load(f)
    xs, ys = [], []
    with open(os.path.join(run_dir, "telemetry.csv")) as f:
        for row in csv.DictReader(f):
            if row["x"] and row["state"] not in ("WAIT_READY", "PREARM", "SET_GUIDED", "ARM"):
                xs.append(float(row["x"]))
                ys.append(float(row["y"]))
    targets = read_targets(os.path.join(run_dir, "events.csv"))

    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot(xs, ys, "-", color="tab:blue", lw=1.5, label="траєкторія (одометрія)")
    ax.plot(0, 0, "s", color="tab:green", ms=9, label="старт")
    obstacles_path = os.path.join(run_dir, "obstacles.txt")
    if os.path.exists(obstacles_path):
        with open(obstacles_path) as f:
            for i, line in enumerate(f):
                x, y, sx, sy = map(float, line.split())
                ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color="black",
                                       label="перешкода" if i == 0 else None))
    for i, (x, y) in enumerate(targets, 1):
        ax.add_patch(Circle((x, y), summary["tolerance"], color="tab:orange", alpha=0.3))
        ax.plot(x, y, "x", color="tab:red", ms=9)
        ax.annotate(f"P{i}", (x, y), textcoords="offset points", xytext=(6, 6))
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    status = "успішно" if summary["success"] else f"невдало: {summary['failure_reason']}"
    ax.set_title(f"{summary['run_name']}: допуск {summary['tolerance']} м, "
                 f"{summary['traveled_m']} м за {summary['mission_time_s']} с, {status}")
    ax.legend(loc="best")
    out = os.path.join(run_dir, "trajectory.png")
    fig.savefig(out, dpi=120, bbox_inches="tight")
    print(f"Збережено {out}")


if __name__ == "__main__":
    main()
