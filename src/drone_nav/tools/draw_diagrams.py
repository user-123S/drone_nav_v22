#!/usr/bin/env python3
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

SIM, EXT, PKG, OK, BAD = "#dbe9f6", "#e8f3e0", "#fdf0d5", "#e3f1dc", "#f8d7d7"
LBL = dict(fc="white", ec="none", alpha=0.9, pad=0.6)


def box(ax, x, y, w, h, text, color, fs=9, bold=False):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h,
                                boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=color, ec="#555555", lw=1.2, zorder=2))
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, zorder=3,
            fontweight="bold" if bold else "normal")


def arrow(ax, pts, label="", at=None, fs=7.5, ls="-", ha="center"):
    for (x1, y1), (x2, y2) in zip(pts[:-2], pts[1:-1]):
        ax.plot([x1, x2], [y1, y2], color="#333", lw=1.0, ls=ls, zorder=1)
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=11,
                                 lw=1.0, color="#333", ls=ls, zorder=1))
    if label:
        if at is None:
            (x1, y1), (x2, y2) = pts[-2], pts[-1]
            at = ((x1 + x2) / 2, (y1 + y2) / 2)
        ax.text(at[0], at[1], label, fontsize=fs, ha=ha, va="center", bbox=LBL, zorder=4)


def structure(path):
    fig, ax = plt.subplots(figsize=(13, 8.6))
    ax.set_xlim(0, 14)
    ax.set_ylim(0, 9.2)
    ax.axis("off")
    ax.add_patch(FancyBboxPatch((0.2, 6.3), 9.1, 2.7, boxstyle="round,pad=0.02",
                                fc="#f4f8fc", ec="#89a", ls="--"))
    ax.text(0.35, 8.8, "Симуляція (Docker-контейнер у WSL2)", fontsize=9, style="italic")
    ax.add_patch(FancyBboxPatch((5.4, 0.25), 8.4, 5.0, boxstyle="round,pad=0.02",
                                fc="#fffaf0", ec="#ca9", ls="--"))
    ax.text(5.55, 5.02, "ROS 2 пакет drone_nav (варіант 22)", fontsize=9, style="italic")

    box(ax, 1.9, 7.5, 2.6, 1.3, "Gazebo Sim\nсвіт maze.sdf, модель Iris,\n2D LiDAR, IMU", SIM)
    box(ax, 7.6, 7.5, 2.6, 1.3, "ArduPilot SITL\nArduCopter 4.8\nAP_DDS (/ap/v1)", SIM)
    box(ax, 1.9, 4.3, 2.8, 1.1, "Cartographer SLAM\n/map 0,05 м,\nTF map→odom→base_link", EXT)
    box(ax, 4.6, 5.75, 1.9, 0.6, "relay /tf → /ap/v1/tf", EXT, fs=8)

    box(ax, 7.6, 3.9, 2.5, 0.9, "mission_manager\nстани, цілі (3)–(4)", PKG, bold=True)
    box(ax, 12.0, 3.9, 2.5, 0.9, "planner\nA*, octile, 8 сусідів", PKG, bold=True)
    box(ax, 12.0, 1.6, 2.5, 0.9, "path_follower\ncmd_vel 20 Гц", PKG, bold=True)
    box(ax, 7.6, 1.6, 2.5, 0.9, "safety_monitor\nсвіжість даних, відстань", PKG, bold=True)
    box(ax, 9.8, 0.75, 1.5, 0.55, "logger", PKG, bold=True)

    arrow(ax, [(3.2, 7.75), (6.3, 7.75)], "стан моделі (JSON, UDP 9002)", fs=7.5)
    arrow(ax, [(6.3, 7.25), (3.2, 7.25)], "команди двигунам", fs=7.5)
    arrow(ax, [(1.9, 6.85), (1.9, 4.85)], "/scan, /imu,\n/odometry", at=(1.9, 5.85))
    arrow(ax, [(3.3, 4.6), (4.6, 4.6), (4.6, 5.45)], "/tf", at=(4.0, 4.6))
    arrow(ax, [(4.6, 6.05), (4.6, 7.0), (6.3, 7.0)], "odom→base_link\n(зовнішня навігація EKF)",
          at=(4.6, 6.55), fs=7)
    arrow(ax, [(3.3, 4.0), (5.4, 4.0)], "/map, TF", at=(4.35, 4.0))
    ax.text(0.3, 2.3, "/map → planner, safety_monitor\nTF map→base_link → усі вузли\n"
            "/scan → planner, path_follower,\n            safety_monitor, logger",
            fontsize=7.2, va="center", bbox=dict(fc="#eef6e8", ec="#9b9", pad=3))
    arrow(ax, [(7.3, 6.85), (7.3, 4.35)], "сервіси\nmode_switch,\narm_motors,\ntakeoff",
          at=(6.55, 5.6), fs=7)
    arrow(ax, [(7.9, 4.35), (7.9, 6.85)], "/ap/v1/status,\npose, origin", at=(8.65, 5.6), fs=7)
    arrow(ax, [(13.25, 1.6), (13.55, 1.6), (13.55, 7.5), (8.9, 7.5)],
          "/ap/v1/cmd_vel\n(TwistStamped, кадр map)", at=(11.3, 7.5), fs=7.5)
    arrow(ax, [(8.85, 4.1), (10.75, 4.1)], "/mission/goal", at=(9.8, 4.32))
    arrow(ax, [(10.75, 3.7), (8.85, 3.7)], "/planner/stats", at=(9.8, 3.48))
    arrow(ax, [(12.3, 3.45), (12.3, 2.05)], "/planned_path", at=(12.95, 2.75), fs=7)
    arrow(ax, [(11.7, 2.05), (11.7, 3.45)], "replan_\nrequest", at=(11.1, 2.75), fs=7)
    arrow(ax, [(8.85, 3.55), (11.1, 2.05)], "/follower/enable", at=(10.15, 2.95), fs=7)
    arrow(ax, [(10.75, 1.75), (8.3, 3.45)], "/follower/status", at=(9.1, 2.35), fs=7)
    arrow(ax, [(7.6, 2.05), (7.6, 3.45)], "/safety/status", at=(7.6, 2.75), fs=7)
    arrow(ax, [(7.6, 1.15), (7.6, 0.75), (9.05, 0.75)], "", fs=7)
    arrow(ax, [(12.0, 1.15), (12.0, 0.75), (10.55, 0.75)], "", fs=7)
    ax.text(6.3, 0.52, "/mission/events та стани всіх вузлів", fontsize=7, bbox=LBL)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def states(path):
    fig, ax = plt.subplots(figsize=(13, 6.4))
    ax.set_xlim(0, 13)
    ax.set_ylim(0.4, 6.6)
    ax.axis("off")
    xs = [1.1, 3.7, 6.3, 8.9, 11.5]
    row1 = ["WAIT_READY", "SET_GUIDED", "ARMING", "TAKEOFF", "PLANNING"]
    for x, n in zip(xs, row1):
        box(ax, x, 5.6, 1.9, 0.7, n, PKG, bold=True)
    box(ax, 11.5, 3.6, 1.9, 0.7, "FOLLOWING", PKG, bold=True)
    box(ax, 11.5, 1.5, 1.9, 0.7, "BLOCKED", PKG, bold=True)
    box(ax, 8.9, 3.6, 1.9, 0.7, "HOLD", PKG, bold=True)
    box(ax, 3.7, 3.6, 1.9, 0.7, "LANDING", PKG, bold=True)
    box(ax, 1.1, 3.6, 1.5, 0.7, "DONE", OK, bold=True)
    box(ax, 6.3, 1.5, 2.1, 0.7, "FAILSAFE", BAD, bold=True)

    lbl = ["теми, TF, сервіси,\nпочаток EKF", "режим GUIDED\n(сервіс)", "armed",
           "висота ≥ 0,9·H"]
    for i in range(4):
        arrow(ax, [(xs[i] + 0.95, 5.6), (xs[i + 1] - 0.95, 5.6)], lbl[i],
              at=((xs[i] + xs[i + 1]) / 2, 6.15), fs=7.5)
    arrow(ax, [(11.5, 5.25), (11.5, 3.95)], "шлях отримано", at=(12.45, 4.6), fs=7.5)
    arrow(ax, [(11.2, 3.25), (11.2, 1.85)], "перешкода /\nшлях\nзаблоковано", at=(10.35, 2.55),
          fs=7)
    arrow(ax, [(11.8, 1.85), (11.8, 3.25)], "новий\nшлях", at=(12.45, 2.55), fs=7)
    arrow(ax, [(10.55, 3.6), (9.85, 3.6)], "")
    ax.text(10.2, 4.05, "e ≤ допуску\n0,5 с", fontsize=7, ha="center", bbox=LBL)
    arrow(ax, [(8.9, 3.95), (8.9, 4.6), (11.0, 4.6), (11.0, 5.25)], "є наступна точка",
          at=(9.9, 4.6), fs=7.5)
    arrow(ax, [(7.95, 3.6), (4.65, 3.6)], "остання точка", at=(6.3, 3.6), fs=7.5)
    arrow(ax, [(2.75, 3.6), (1.85, 3.6)], "")
    ax.text(2.3, 3.15, "disarmed", fontsize=7.5, ha="center", bbox=LBL)
    arrow(ax, [(5.25, 1.5), (3.7, 1.5), (3.7, 3.25)], "команда LAND", at=(4.3, 1.5), fs=7.5)
    ax.plot([0.15, 10.45], [4.95, 4.95], color="#b55", ls="--", lw=1)
    arrow(ax, [(6.9, 4.95), (6.9, 1.85)], "тайм-аут готовності,\nзльоту або плану;\nвідмова сервісу;\nшлях не знайдено",
          at=(6.9, 2.7), fs=7, ls="--")
    arrow(ax, [(10.55, 3.45), (10.0, 3.0), (7.35, 1.75)],
          "тайм-аут ділянки, втрата даних,\nкритична відстань", at=(8.75, 2.3), fs=7, ls="--")
    arrow(ax, [(10.55, 1.5), (7.35, 1.5)], "replan_timeout", at=(8.95, 1.27), fs=7.5, ls="--")
    ax.text(0.2, 0.62, "Пунктир — аварійні переходи. Також з будь-якого стану польоту: тайм-аут місії "
            "(600 с) або неочікуване роззброєння.", fontsize=8, style="italic")
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/img")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    structure(os.path.join(a.out, "structure.png"))
    states(os.path.join(a.out, "states.png"))
    print("ok:", a.out)


if __name__ == "__main__":
    main()
