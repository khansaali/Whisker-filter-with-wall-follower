#!/usr/bin/env python3
"""
Create a clean, editable-by-regeneration system architecture figure
for the virtual-whisker wall-following paper.
Outputs PNG and PDF in the current directory.

Run:
  python3 system_architecture.py
"""
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch


def box(ax, xy, width, height, title, subtitle="", face="#f5f7fa"):
    x, y = xy
    patch = FancyBboxPatch(
        (x, y), width, height,
        boxstyle="round,pad=0.02,rounding_size=0.025",
        linewidth=1.4, edgecolor="#263238", facecolor=face
    )
    ax.add_patch(patch)
    ax.text(x + width/2, y + height*0.64, title,
            ha="center", va="center", fontsize=11, weight="bold")
    if subtitle:
        ax.text(x + width/2, y + height*0.30, subtitle,
                ha="center", va="center", fontsize=8.5, wrap=True)


def arrow(ax, start, end, label=None):
    patch = FancyArrowPatch(
        start, end, arrowstyle="-|>", mutation_scale=14,
        linewidth=1.4, color="#37474f"
    )
    ax.add_patch(patch)
    if label:
        mx = (start[0] + end[0]) / 2
        my = (start[1] + end[1]) / 2
        ax.text(mx, my + 0.035, label, ha="center", va="bottom", fontsize=8)


def main():
    fig, ax = plt.subplots(figsize=(12, 5.8))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")

    box(ax, (0.035, 0.59), 0.19, 0.20,
        "F1TENTH simulator", "Levine track / vehicle state", "#e8f1fb")
    box(ax, (0.285, 0.59), 0.19, 0.20,
        "2D LiDAR", "Raw LaserScan: /scan", "#e8f1fb")
    box(ax, (0.535, 0.59), 0.19, 0.20,
        "Virtual-whisker filter", "Select N angular beams\nand apply length threshold", "#eaf5ea")
    box(ax, (0.785, 0.59), 0.18, 0.20,
        "Wall-following", "Estimate wall distance\nand compute steering", "#fff3e0")

    arrow(ax, (0.225, 0.69), (0.285, 0.69), "/scan")
    arrow(ax, (0.475, 0.69), (0.535, 0.69), "LaserScan")
    arrow(ax, (0.725, 0.69), (0.785, 0.69), "/whisker_scan")

    box(ax, (0.785, 0.19), 0.18, 0.19,
        "Drive command", "/drive: speed + steering", "#fff3e0")
    box(ax, (0.285, 0.19), 0.19, 0.19,
        "Evaluation logger", "Odometry + LiDAR metrics\nlap / progress / clearance", "#f3eafa")
    arrow(ax, (0.875, 0.59), (0.875, 0.38), "/drive")
    arrow(ax, (0.38, 0.59), (0.38, 0.38), "/ego_racecar/odom\nand /scan")
    arrow(ax, (0.785, 0.285), (0.225, 0.285), "Vehicle motion feedback",)
    ax.text(0.5, 0.92,
            "ROS 2 architecture: LiDAR-based virtual-whisker wall following",
            ha="center", va="center", fontsize=14, weight="bold")
    ax.text(0.5, 0.06,
            "Simulation-only evaluation | ROS 2 Foxy | F1TENTH Gym",
            ha="center", va="center", fontsize=9, color="#455a64")

    fig.tight_layout()
    fig.savefig("system_architecture.png", dpi=300, bbox_inches="tight")
    fig.savefig("system_architecture.pdf", bbox_inches="tight")
    print("Saved system_architecture.png and system_architecture.pdf")


if __name__ == "__main__":
    main()
