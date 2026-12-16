#!/usr/bin/env python3
import argparse
import csv
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle


MAZE_WALLS = [(-10, -10, -10, 10), (-10, -10, 10, -10), (10, -10, 10, 7), (-10, 10, 10, 10),
              (-7, -7, 10, -7), (-7, -7, -7, 7), (-4, -4, 10, -4), (-4, -4, -4, 4),
              (-1, -1, 10, -1), (-1, -1, -1, 7), (-4, 7, -4, 10), (-1, 4, 1, 4), (2, 7, 10, 7),
              (5, 2, 5, 7)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None)
    ap.add_argument("--map", default=None, help="файл .npz від tools/save_map.py")
    ap.add_argument("--obstacle", type=float, nargs=2, action="append", default=[],
                    metavar=("X", "Y"), help="центр доданої перешкоди 0,4x0,4 м (система карти)")
    ap.add_argument("--walls", type=float, nargs=2, default=None, metavar=("SX", "SY"),
                    help="намалювати стіни maze.sdf для спавну (SX, SY), напр. 8.2 1.4")
    ap.add_argument("--xlim", type=float, nargs=2, default=None)
    ap.add_argument("--ylim", type=float, nargs=2, default=None)
    a = ap.parse_args()

    events = [json.loads(line) for line in open(os.path.join(a.run_dir, "events.jsonl"),
                                                encoding="utf-8") if line.strip()]
    traj = list(csv.DictReader(open(os.path.join(a.run_dir, "trajectory.csv"), encoding="utf-8")))
    xs = [float(r["x"]) for r in traj]
    ys = [float(r["y"]) for r in traj]

    fig, ax = plt.subplots(figsize=(9, 6))
    if a.map:
        import numpy as np
        m = np.load(a.map)
        g, res = m["grid"], float(m["res"])
        img = np.full(g.shape, 0.75)
        img[(g >= 0) & (g < 50)] = 1.0
        img[g >= 50] = 0.15
        ox, oy = float(m["ox"]), float(m["oy"])
        ax.imshow(img, cmap="gray", origin="lower", vmin=0, vmax=1,
                  extent=[ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res])
    if a.walls:
        sx, sy = a.walls
        for i, (x1, y1, x2, y2) in enumerate(MAZE_WALLS):
            ax.plot([x1 - sx, x2 - sx], [y1 - sy, y2 - sy], color="#333", lw=4,
                    solid_capstyle="butt", label="стіни maze.sdf" if i == 0 else None)
    for i, (ox_, oy_) in enumerate(a.obstacle):
        ax.add_patch(Rectangle((ox_ - 0.2, oy_ - 0.2), 0.4, 0.4, color="#8e44ad", alpha=0.8,
                               label="додана перешкода" if i == 0 else None))
    targets, tol = [], None
    for e in events:
        d = e.get("data", {})
        if e["event"] == "takeoff_done":
            targets = d.get("targets", [])
            ax.plot(d["x0"], d["y0"], "ks", ms=9, label="старт")
        if e["event"] == "mission_config":
            tol = d.get("waypoint_tolerance")
    first_label, replan_label = True, True
    for e in events:
        if e["event"] != "path_planned" or "path" not in e["data"]:
            continue
        p = e["data"]["path"]
        rep = e["data"].get("replan")
        ax.plot([q[0] for q in p], [q[1] for q in p], "--" if rep else "-",
                color="#e08a00" if rep else "#7aa6d6", lw=1.5,
                label=("перебудований шлях" if rep and replan_label else
                       "запланований шлях" if not rep and first_label else None))
        if rep:
            replan_label = False
        else:
            first_label = False
    ax.plot(xs, ys, color="#c0392b", lw=2, label="фактична траєкторія")
    for i, (tx, ty) in enumerate(targets, 1):
        ax.plot(tx, ty, "o", color="#1e8449", ms=7)
        if tol:
            ax.add_patch(Circle((tx, ty), tol, fill=False, color="#1e8449", lw=1))
        ax.annotate(f"P{i}", (tx, ty), textcoords="offset points", xytext=(6, 6))
    stops = [e["data"] for e in events if e["event"] == "obstacle_stop" and "x" in e["data"]]
    for i, d in enumerate(stops):
        ax.plot(d["x"], d["y"], "kx", ms=10, mew=2,
                label="зупинка перед перешкодою" if i == 0 else None)
    ax.set_aspect("equal")
    if a.xlim:
        ax.set_xlim(*a.xlim)
    if a.ylim:
        ax.set_ylim(*a.ylim)
    ax.grid(alpha=0.3)
    ax.set_xlabel("x, м (система карти)")
    ax.set_ylabel("y, м")
    title = os.path.basename(os.path.normpath(a.run_dir))
    ax.set_title(f"Політ {title}" + (f", допуск {tol} м" if tol else ""))
    ax.legend(loc="best", fontsize=9)
    fig.tight_layout()
    out = a.out or os.path.join(a.run_dir, "run.png")
    fig.savefig(out, dpi=150)
    print(out)


if __name__ == "__main__":
    main()
