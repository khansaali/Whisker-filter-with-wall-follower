#!/usr/bin/env python3
"""
Plot one or more logged trajectories over the Levine map image.

Example:
  python3 plot_trajectory.py \
    --map /sim_ws/src/f1tenth_gym_ros/maps/levine.png \
    --trajectory successful_run.csv \
    --trajectory failed_run.csv \
    --labels "Completed" "Lost track" \
    --output trajectory_overlay

IMPORTANT:
Map image pixels and odometry world coordinates need a known map
resolution/origin to align correctly. By default this script plots the
trajectory in its own x-y axes. To overlay on the map, provide:
  --resolution METRES_PER_PIXEL --origin-x WORLD_X --origin-y WORLD_Y
The map origin is the world coordinate of the bottom-left map pixel.
"""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def read_xy(filename):
    xs, ys = [], []
    with open(filename, newline="") as f:
        reader = csv.DictReader(f)
        required = {"x", "y"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"{filename} must contain x and y CSV columns")
        for row in reader:
            try:
                xs.append(float(row["x"]))
                ys.append(float(row["y"]))
            except (TypeError, ValueError):
                continue
    if not xs:
        raise ValueError(f"No trajectory samples found in {filename}")
    return np.asarray(xs), np.asarray(ys)


def main():
    ap = argparse.ArgumentParser()

    ap.add_argument("--map", dest="map_file",
                    help="Levine map PNG")

    ap.add_argument("--trajectory", action="append",
                    default=None,
                    help="Trajectory CSV; repeat for multiple runs")

    ap.add_argument("--labels", nargs="*",
                    help="Legend labels in same order")

    ap.add_argument("--resolution", type=float,
                    help="Map resolution in metres/pixel")

    ap.add_argument("--origin-x", type=float, default=0.0)
    ap.add_argument("--origin-y", type=float, default=0.0)

    ap.add_argument("--output", default="trajectory_overlay")
    ap.add_argument("--title",
                    default="Vehicle trajectories on the Levine track")

    args = ap.parse_args()

    # Automatically use your trajectory CSV if none is provided
    if not args.trajectory:
        args.trajectory = [
            "/sim_ws/src/ftg_racer/results/trajectory.csv"
        ]

    fig, ax = plt.subplots(figsize=(9, 7))

    if args.map_file:
        img = plt.imread(args.map_file)

        if args.resolution:
            h, w = img.shape[:2]
            extent = (
                args.origin_x,
                args.origin_x + w * args.resolution,
                args.origin_y,
                args.origin_y + h * args.resolution,
            )

            ax.imshow(img, cmap="gray", origin="upper",
                      extent=extent)

            ax.set_xlabel("x (m)")
            ax.set_ylabel("y (m)")

        else:
            ax.imshow(img, cmap="gray", origin="upper")
            ax.set_xlabel("map pixel x")
            ax.set_ylabel("map pixel y")

            print("NOTE: Map resolution/origin not supplied.")

    labels = args.labels or []

    for i, csv_file in enumerate(args.trajectory):

        if not Path(csv_file).exists():
            print(f"ERROR: CSV file not found: {csv_file}")
            continue

        x, y = read_xy(csv_file)

        label = (
            labels[i] if i < len(labels)
            else Path(csv_file).stem
        )

        if args.map_file and not args.resolution:
            print(
                f"{label}: x=[{x.min():.2f},{x.max():.2f}], "
                f"y=[{y.min():.2f},{y.max():.2f}] m"
            )
            continue

        ax.plot(x, y, linewidth=1.5, label=label)
        ax.scatter(x[0], y[0], marker="o", s=28)
        ax.scatter(x[-1], y[-1], marker="x", s=35)

    if not (args.map_file and not args.resolution):
        ax.legend()

    ax.set_title(args.title)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.2)

    fig.tight_layout()

    fig.savefig(args.output + ".png",
                dpi=300, bbox_inches="tight")

    fig.savefig(args.output + ".pdf",
                bbox_inches="tight")

    print(f"Saved {args.output}.png and {args.output}.pdf")


if __name__ == "__main__":
    main()