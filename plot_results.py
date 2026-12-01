#!/usr/bin/env python3

import csv
import glob
import os
import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# ==================================================
# DIRECTORIES
# ==================================================

RESULTS_DIR = "/sim_ws/src/ftg_racer/results"
MEDIA_DIR = "/sim_ws/src/ftg_racer/media"

os.makedirs(MEDIA_DIR, exist_ok=True)

files = sorted(glob.glob(os.path.join(RESULTS_DIR, "*.csv")))

REQUIRED = {
    "label",
    "completed_laps",
    "total_distance_m",
    "run_duration_wall_s",
    "total_collisions",
    "status"
}

print("=" * 65)
print("TACTILE WALL FOLLOWING - EXPERIMENT ANALYSIS")
print("=" * 65)

print(f"CSV files discovered: {len(files)}")


# ==================================================
# READ ALL EXPERIMENT RECORDS
# ==================================================

attempts = []

for path in files:

    filename = os.path.basename(path)

    try:

        with open(path, "r", newline="", encoding="utf-8-sig") as f:

            reader = csv.DictReader(f)

            if not reader.fieldnames:
                continue

            columns = {
                c.strip() for c in reader.fieldnames if c
            }

            if not REQUIRED.issubset(columns):
                print(f"SKIPPED (different CSV format): {filename}")
                continue

            for row in reader:

                try:

                    label = row["label"].strip()

                    def number(column):
                        value = row.get(column, "").strip()

                        if value == "":
                            return None

                        value = float(value)

                        return value if math.isfinite(value) else None

                    record = {
                        "label": label,
                        "completed_laps": number("completed_laps"),
                        "distance": number("total_distance_m"),
                        "duration": number("run_duration_wall_s"),
                        "partial_distance": number("partial_lap_distance_m"),
                        "collisions": number("total_collisions"),
                        "min_range": number("run_min_lidar_range_m"),
                        "status": row.get("status", "").strip(),
                        "track": row.get("track", "").strip(),
                        "source": filename
                    }

                    attempts.append(record)

                except (ValueError, TypeError, KeyError) as error:
                    print(f"Invalid row in {filename}: {error}")

    except (OSError, csv.Error, UnicodeError) as error:
        print(f"ERROR reading {filename}: {error}")


if not attempts:
    raise SystemExit(
        "No compatible experiment records found. "
        "Check the CSV headers."
    )


# ==================================================
# GROUP BY CONFIGURATION
# ==================================================

grouped = defaultdict(list)

for attempt in attempts:
    grouped[attempt["label"]].append(attempt)

labels = sorted(grouped.keys())

print("\nEXPERIMENT RECORDS")
print("-" * 65)

for label in labels:

    runs = grouped[label]

    print(f"\n{label}")

    for i, run in enumerate(runs, 1):

        print(
            f" Attempt {i}: "
            f"Distance={run['distance']} m | "
            f"Laps={run['completed_laps']} | "
            f"Collisions={run['collisions']} | "
            f"Status={run['status']}"
        )


# ==================================================
# GENERAL PLOTTING FUNCTION
# ==================================================

def create_attempt_plot(
    metric,
    ylabel,
    title,
    filename,
    marker="o"
):

    fig, ax = plt.subplots(
        figsize=(max(12, len(labels) * 1.2), 7)
    )

    for i, label in enumerate(labels):

        runs = grouped[label]

        values = [
            run[metric]
            for run in runs
            if run[metric] is not None
        ]

        if not values:
            continue

        # Show individual attempts
        positions = [
            i + (j - (len(values) - 1) / 2) * 0.08
            for j in range(len(values))
        ]

        ax.scatter(
            positions,
            values,
            s=75,
            marker=marker
        )

        # Mean across attempts
        mean_value = sum(values) / len(values)

        ax.hlines(
            mean_value,
            i - 0.25,
            i + 0.25,
            linewidth=2
        )

    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=50, ha="right")

    ax.set_xlabel("Experimental configuration")
    ax.set_ylabel(ylabel)
    ax.set_title(title)

    ax.grid(axis="y", linestyle="--", alpha=0.4)

    fig.tight_layout()

    output = os.path.join(MEDIA_DIR, filename)

    fig.savefig(
        output,
        dpi=300,
        bbox_inches="tight"
    )

    plt.close(fig)

    print(f"GRAPH CREATED: {output}")


# ==================================================
# GRAPH 1: TOTAL DISTANCE
# ==================================================

create_attempt_plot(
    metric="distance",
    ylabel="Total distance travelled (m)",
    title="Navigation Performance: Total Distance",
    filename="total_distance_comparison.png"
)


# ==================================================
# GRAPH 2: COMPLETED LAPS
# ==================================================

create_attempt_plot(
    metric="completed_laps",
    ylabel="Completed laps",
    title="Navigation Performance: Completed Laps",
    filename="completed_laps_comparison.png",
    marker="s"
)


# ==================================================
# GRAPH 3: COLLISIONS
# ==================================================

create_attempt_plot(
    metric="collisions",
    ylabel="Total collisions",
    title="Safety Evaluation: Collision Count",
    filename="collision_comparison.png",
    marker="^"
)


# ==================================================
# GRAPH 4: RUN DURATION
# ==================================================

create_attempt_plot(
    metric="duration",
    ylabel="Run duration (seconds)",
    title="Experimental Run Duration",
    filename="run_duration_comparison.png",
    marker="D"
)


# ==================================================
# GRAPH 5: MINIMUM LIDAR RANGE
# ==================================================

create_attempt_plot(
    metric="min_range",
    ylabel="Minimum LiDAR range (m)",
    title="Minimum LiDAR Range During Navigation",
    filename="minimum_lidar_range_comparison.png",
    marker="v"
)


# ==================================================
# SUMMARY REPORT
# ==================================================

print("\n")
print("=" * 85)
print("EXPERIMENT SUMMARY")
print("=" * 85)

for label in labels:

    runs = grouped[label]

    def average(metric):
        values = [
            r[metric] for r in runs
            if r[metric] is not None
        ]

        return sum(values) / len(values) if values else None

    completed = sum(
        1 for r in runs
        if r["completed_laps"] is not None
        and r["completed_laps"] > 0
    )

    failed = sum(
        1 for r in runs
        if r["status"] != "completed"
    )

    print(f"\nConfiguration: {label}")
    print(f"Attempts: {len(runs)}")
    print(f"Attempts with completed laps: {completed}")
    print(f"Attempts not marked completed: {failed}")

    for metric, name in [
        ("distance", "Mean distance (m)"),
        ("completed_laps", "Mean completed laps"),
        ("duration", "Mean duration (s)"),
        ("collisions", "Mean collisions"),
        ("min_range", "Mean minimum LiDAR range (m)")
    ]:

        value = average(metric)

        print(
            f"{name}: "
            f"{value:.3f}" if value is not None
            else f"{name}: N/A"
        )

print("\n" + "=" * 65)
print(f"Total recorded attempts: {len(attempts)}")
print(f"Configurations: {len(labels)}")
print(f"Output directory: {MEDIA_DIR}")
print("Analysis complete.")
print("=" * 65)
