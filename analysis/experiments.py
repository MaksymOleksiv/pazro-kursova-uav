"""Зведення результатів експериментів (розділи 9–10 методички).

Читає results/runs/*/summary.json і будує:
  results/experiments.csv     — усі запуски, по рядку на запуск
  results/scenarios_table.md  — сценарії T2–T4
  results/T5_table.md         — T5: середнє ± стандартне відхилення за значенням допуску
  results/T5_tolerance.png    — графіки залежностей від допуску
  results/scenarios.png       — траєкторії T2, T3, T4
    python3 analysis/experiments.py
"""
import csv
import glob
import argparse
import json
import os
import statistics
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from plot_run import read_targets  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
RESULTS = os.path.join(ROOT, "results")

COLUMNS = [
    ("run_name", "Запуск"), ("scenario", "Сценарій"), ("tolerance", "Допуск, м"),
    ("success", "Успіх"), ("points_reached", "Точок"),
    ("planned_length_m", "Запланований шлях, м"), ("traveled_m", "Пройдено, м"),
    ("planning_ms_mean", "Час планування, мс"), ("expanded_total", "Розгорнуто клітин"),
    ("replans", "Перебудов"), ("straight_moves", "Гориз./верт. переходів"),
    ("diagonal_moves", "Діагональних переходів"), ("turns", "Поворотів"),
    ("mission_time_s", "Час місії, с"), ("min_obstacle_distance_m", "Мін. відстань, м"),
    ("point_error_mean_m", "Сер. похибка точки, м"), ("point_error_max_m", "Макс. похибка, м"),
]


def load_runs(runs_dir):
    runs = []
    for path in sorted(glob.glob(os.path.join(runs_dir, "*", "summary.json"))):
        with open(path) as f:
            data = json.load(f)
        data["_dir"] = os.path.dirname(path)
        runs.append(data)
    return runs


def fmt(value):
    if isinstance(value, bool):
        return "так" if value else "ні"
    if value is None:
        return "—"
    if isinstance(value, float):
        return f"{value:.3f}".rstrip("0").rstrip(".") if abs(value) < 100 else f"{value:.1f}"
    return str(value)


def write_csv(runs):
    with open(os.path.join(RESULTS, "experiments.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([key for key, _ in COLUMNS] + ["failure_reason", "point_errors_m"])
        for r in runs:
            writer.writerow([r.get(key) for key, _ in COLUMNS]
                            + [r.get("failure_reason"), " ".join(map(str, r["point_errors_m"]))])


def markdown_table(headers, rows):
    lines = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(headers)]
    lines += ["| " + " | ".join(row) + " |" for row in rows]
    return "\n".join(lines) + "\n"


def write_scenarios_table(runs):
    chosen = [r for r in runs if r["scenario"] in ("T2", "T3", "T4")]
    keys = [k for k, _ in COLUMNS if k not in ("run_name", "tolerance")]
    headers = [title for k, title in COLUMNS if k in keys]
    rows = [[fmt(r.get(k)) for k in keys] for r in chosen]
    with open(os.path.join(RESULTS, "scenarios_table.md"), "w") as f:
        f.write("# Сценарії T2–T4 (базові параметри варіанта 12)\n\n")
        f.write(markdown_table(headers, rows))


def mean_sd(values):
    values = [v for v in values if v is not None]
    if not values:
        return None, None
    return statistics.mean(values), (statistics.stdev(values) if len(values) > 1 else 0.0)


T5_METRICS = [
    ("point_error_mean_m", "Сер. похибка точки, м", 3),
    ("point_error_max_m", "Макс. похибка точки, м", 3),
    ("mission_time_s", "Час місії, с", 1),
    ("traveled_m", "Пройдено, м", 2),
    ("planned_length_m", "Запланований шлях, м", 2),
    ("planning_ms_mean", "Час планування, мс", 0),
    ("expanded_total", "Розгорнуто клітин", 0),
    ("replans", "Перебудов", 1),
    ("min_obstacle_distance_m", "Мін. відстань до перешкод, м", 2),
]


def group_t5(runs):
    groups = defaultdict(list)
    for r in runs:
        if r["scenario"] == "T5":
            groups[float(r["tolerance"])].append(r)
    return dict(sorted(groups.items()))


def write_t5_table(groups):
    headers = ["Показник"] + [f"допуск {tol:.2f} м (n={len(rs)})" for tol, rs in groups.items()]
    rows = []
    for key, title, digits in T5_METRICS:
        row = [title]
        for rs in groups.values():
            m, sd = mean_sd([r.get(key) for r in rs])
            row.append("—" if m is None else f"{m:.{digits}f} ± {sd:.{digits}f}")
        rows.append(row)
    row = ["Успішних місій"]
    for rs in groups.values():
        row.append(f"{sum(r['success'] for r in rs)}/{len(rs)}")
    rows.append(row)
    with open(os.path.join(RESULTS, "T5_table.md"), "w") as f:
        f.write("# T5: вплив допустимої помилки досягнення точки (середнє ± ст. відхилення)\n\n")
        f.write(markdown_table(headers, rows))


def plot_t5(groups):
    tols = list(groups)
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))

    ax = axes[0][0]
    for tol, rs in groups.items():
        errors = [e for r in rs for e in r["point_errors_m"]]
        ax.scatter([tol] * len(errors), errors, color="tab:blue", alpha=0.35, s=18)
    means = [mean_sd([r["point_error_mean_m"] for r in rs])[0] for rs in groups.values()]
    maxes = [max((r["point_error_max_m"] or 0) for r in rs) for rs in groups.values()]
    ax.plot(tols, means, "o-", color="tab:blue", label="середня похибка")
    ax.plot(tols, maxes, "s--", color="tab:red", label="максимальна похибка")
    ax.plot([0, max(tols) * 1.1], [0, max(tols) * 1.1], ":", color="gray", label="похибка = допуск")
    ax.set_title("Похибка досягнення точки")
    ax.set_ylabel("м")
    ax.legend(fontsize=8)

    for ax, key, title, unit in [(axes[0][1], "mission_time_s", "Час місії", "с"),
                                 (axes[1][0], "traveled_m", "Фактично пройдена відстань", "м")]:
        stats = [mean_sd([r[key] for r in rs]) for rs in groups.values()]
        ax.errorbar(tols, [m for m, _ in stats], yerr=[sd for _, sd in stats],
                    fmt="o-", capsize=4, color="tab:green")
        for tol, rs in groups.items():
            ax.scatter([tol] * len(rs), [r[key] for r in rs], color="tab:green", alpha=0.35, s=18)
        ax.set_title(title)
        ax.set_ylabel(unit)

    ax = axes[1][1]
    rates = [100 * sum(r["success"] for r in rs) / len(rs) for rs in groups.values()]
    ax.bar([f"{t:.2f}" for t in tols], rates, color="tab:purple")
    ax.set_ylim(0, 105)
    ax.set_title("Успішні місії")
    ax.set_ylabel("%")

    for ax in axes.flat:
        ax.grid(alpha=0.3)
        if ax is not axes[1][1]:
            ax.set_xlabel("допустима помилка, м")
    axes[1][1].set_xlabel("допустима помилка, м")
    fig.suptitle("T5: вплив допустимої помилки досягнення точки (маршрут R12, Weighted A*)")
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "T5_tolerance.png"), dpi=120)


def read_track(run_dir):
    xs, ys = [], []
    with open(os.path.join(run_dir, "telemetry.csv")) as f:
        for row in csv.DictReader(f):
            if row["x"] and row["state"] not in ("WAIT_READY", "PREARM", "SET_GUIDED", "ARM"):
                xs.append(float(row["x"]))
                ys.append(float(row["y"]))
    return xs, ys


def plot_scenarios(runs):
    chosen = [r for r in runs if r["scenario"] in ("T2", "T3", "T4")]
    if not chosen:
        return
    titles = {"T2": "T2: без перешкод", "T3": "T3: перешкода до зльоту",
              "T4": "T4: перешкода з'являється в польоті"}
    fig, axes = plt.subplots(len(chosen), 1, figsize=(9, 3.6 * len(chosen)), squeeze=False)
    for ax, r in zip(axes[:, 0], chosen):
        xs, ys = read_track(r["_dir"])
        targets = read_targets(os.path.join(r["_dir"], "events.csv"))
        ax.plot(xs, ys, "-", color="tab:blue", lw=1.5, label="траєкторія")
        obstacles = os.path.join(r["_dir"], "obstacles.txt")
        if os.path.exists(obstacles):
            with open(obstacles) as f:
                for line in f:
                    x, y, sx, sy = map(float, line.split())
                    ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color="black"))
        for i, (x, y) in enumerate(targets, 1):
            ax.add_patch(Circle((x, y), r["tolerance"], color="tab:orange", alpha=0.3))
            ax.plot(x, y, "x", color="tab:red")
            ax.annotate(f"P{i}", (x, y), textcoords="offset points", xytext=(5, 5))
        ax.plot(0, 0, "s", color="tab:green")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_title(f"{titles[r['scenario']]} — перебудов {r['replans']}, "
                     f"{r['traveled_m']} м, {r['mission_time_s']} с, "
                     f"мін. відстань {r['min_obstacle_distance_m']} м")
    axes[-1, 0].set_xlabel("x, м")
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "scenarios.png"), dpi=120)


def main():
    global RESULTS
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", default=os.path.join(RESULTS, "runs"))
    parser.add_argument("--out", default=RESULTS)
    args = parser.parse_args()
    RESULTS = args.out
    os.makedirs(RESULTS, exist_ok=True)
    runs = load_runs(args.runs)
    if not runs:
        raise SystemExit("немає results/runs/*/summary.json")
    write_csv(runs)
    write_scenarios_table(runs)
    plot_scenarios(runs)
    groups = group_t5(runs)
    if groups:
        write_t5_table(groups)
        plot_t5(groups)
    print(f"Оброблено {len(runs)} запусків, T5: "
          + ", ".join(f"{t:.2f} м × {len(rs)}" for t, rs in groups.items()))
    print(f"Таблиці й графіки: {RESULTS}")


if __name__ == "__main__":
    main()
