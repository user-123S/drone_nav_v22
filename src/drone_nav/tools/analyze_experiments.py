#!/usr/bin/env python3
import argparse
import csv
import os
import statistics as st
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

PARAM = "waypoint_tolerance"
COLUMNS = [
    ("planned_length_m", "Довжина запланованого шляху, м"),
    ("traveled_distance_m", "Пройдена відстань, м"),
    ("planning_time_ms", "Час планування, мс"),
    ("expanded_cells", "Розгорнуті клітини, шт."),
    ("replans", "Перебудови, шт."),
    ("straight_transitions", "Гориз./верт. переходи, шт."),
    ("diagonal_transitions", "Діагональні переходи, шт."),
    ("turns", "Повороти, шт."),
    ("mission_time_s", "Тривалість місії, с"),
    ("min_distance_m", "Мін. відстань до перешкод, м"),
    ("mean_wp_error_m", "Середня похибка точки, м"),
    ("max_wp_error_m", "Макс. похибка точки, м"),
    ("success", "Успішність"),
]


def to_float(v):
    if v in ("", None):
        return None
    if v in ("True", "False"):
        return 1.0 if v == "True" else 0.0
    return float(v)


def load(path, prefix=None, exclude=None):
    groups = defaultdict(list)
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if prefix and not row["experiment"].startswith(prefix):
                continue
            if exclude and exclude in row["experiment"]:
                continue
            groups[float(row[PARAM])].append(row)
    return dict(sorted(groups.items()))


def aggregate(rows, key):
    vals = [to_float(r[key]) for r in rows]
    vals = [v for v in vals if v is not None]
    if not vals:
        return None, None
    return st.mean(vals), (st.stdev(vals) if len(vals) > 1 else 0.0)


def fmt(mean, std, key):
    if mean is None:
        return "—"
    if key == "success":
        return f"{mean * 100:.0f} %"
    digits = 0 if key in ("expanded_cells", "replans", "straight_transitions",
                          "diagonal_transitions", "turns") else 3 if "error" in key else 2
    s = f"{mean:.{digits}f}"
    return s + (f" ± {std:.{digits}f}" if std else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--out", default="results")
    ap.add_argument("--prefix", default=None, help="враховувати лише експерименти з цим префіксом")
    ap.add_argument("--exclude", default=None, help="пропустити експерименти, що містять цей текст")
    a = ap.parse_args()
    groups = load(a.csv, a.prefix, a.exclude)
    if len(groups) < 3:
        print(f"Увага: знайдено {len(groups)} значень параметра, потрібно щонайменше 3")
    os.makedirs(a.out, exist_ok=True)

    tols = list(groups)
    header = "| Показник | " + " | ".join(f"e_доп = {t:.2f} м (n={len(groups[t])})"
                                          for t in tols) + " |"
    lines = [header, "|" + "---|" * (len(tols) + 1)]
    agg = {}
    for key, title in COLUMNS:
        cells = []
        for t in tols:
            m, s = aggregate(groups[t], key)
            agg[(t, key)] = (m, s)
            cells.append(fmt(m, s, key))
        lines.append(f"| {title} | " + " | ".join(cells) + " |")
    table = "\n".join(lines)
    with open(os.path.join(a.out, "table.md"), "w", encoding="utf-8") as f:
        f.write(table + "\n")
    print(table)

    plots = [("mission_time_s", "Тривалість місії, с"),
             ("mean_wp_error_m", "Середня похибка точки, м"),
             ("traveled_distance_m", "Пройдена відстань, м")]
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8))
    for ax, (key, title) in zip(axes, plots):
        means = [agg[(t, key)][0] for t in tols]
        stds = [agg[(t, key)][1] or 0 for t in tols]
        ax.errorbar(tols, means, yerr=stds, marker="o", capsize=4, color="#2a6fbb", lw=2)
        ax.set_xticks(tols)
        ax.set_xlabel("Допустима помилка досягнення точки, м")
        ax.set_title(title)
        ax.grid(alpha=0.3)
        if key == "mean_wp_error_m":
            ax.plot(tols, tols, "--", color="#999", lw=1, label="межа допуску")
            ax.legend()
    fig.suptitle("Вплив допустимої помилки на роботу системи (варіант 22, R08, A*)")
    fig.tight_layout()
    out_png = os.path.join(a.out, "tolerance_effect.png")
    fig.savefig(out_png, dpi=150)
    print(f"\nТаблиця: {os.path.join(a.out, 'table.md')}\nГрафік:  {out_png}")


if __name__ == "__main__":
    main()
