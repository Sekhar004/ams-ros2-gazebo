#!/usr/bin/env python3
"""Plot the latest mission: trajectory on the map + per-leg bar charts (figures for the report)."""
import csv, glob, os
import numpy as np, yaml
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
MAPY = os.path.join(HERE, "..", "src", "ams_simbot", "maps", "ams_arena.yaml")
OUT = os.path.expanduser("~/ams_results")


def main():
    summ = sorted(glob.glob(f"{OUT}/mission_*_summary.csv"))
    traj = sorted(glob.glob(f"{OUT}/mission_*_trajectory.csv"))
    if not summ:
        print("No mission results in ~/ams_results yet - run the navigation mission first."); return
    rows = list(csv.DictReader(open(summ[-1])))
    t = np.genfromtxt(traj[-1], delimiter=",", names=True)
    y = yaml.safe_load(open(MAPY))
    with open(os.path.join(os.path.dirname(MAPY), y["image"]), "rb") as f:
        f.readline(); w, h = map(int, f.readline().split()); f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    r, ox, oy = y["resolution"], y["origin"][0], y["origin"][1]
    ext = [ox, ox + w * r, oy, oy + h * r]

    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    ax[0].imshow(img, cmap="gray", extent=ext)
    ax[0].plot(t["x"], t["y"], "r-", lw=1.5, label="robot trajectory")
    for i, rw in enumerate(rows, 1):
        ax[0].plot(float(rw["goal_x"]), float(rw["goal_y"]), "bo" if int(rw["success"]) else "mx", ms=9)
        ax[0].annotate(f"WP{i}", (float(rw["goal_x"]), float(rw["goal_y"])), color="b", xytext=(5, 5), textcoords="offset points")
    ax[0].plot(0, 0, "g^", ms=11, label="start"); ax[0].legend(loc="lower left")
    ax[0].set_title("Autonomous navigation (Nav2) - trajectory"); ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]")
    legs = [f"WP{r['leg']}" for r in rows]
    x = np.arange(len(rows))
    ax[1].bar(x - 0.2, [float(r["duration_sim_s"]) for r in rows], 0.4, label="time [s]")
    ax[1].bar(x + 0.2, [float(r["path_length_m"]) for r in rows], 0.4, label="path length [m]")
    ax[1].set_xticks(x); ax[1].set_xticklabels(legs); ax[1].legend(); ax[1].set_title("Per-leg performance")
    ok = sum(int(r["success"]) for r in rows)
    fig.suptitle(f"Mission result: {ok}/{len(rows)} waypoints reached")
    plt.tight_layout(); fig.savefig(f"{OUT}/mission_plot.png", dpi=150)
    print(f"figure -> {OUT}/mission_plot.png   ({ok}/{len(rows)} waypoints reached)")


if __name__ == "__main__":
    main()
