import csv
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def load_track(path):
    pts = []
    with open(path) as f:
        for line in f:
            try:
                vals = [float(q) for q in line.strip().replace(';', ',').split(',')]
            except ValueError:
                continue
            if len(vals) >= 2:
                pts.append(vals[:2])
    return np.array(pts)


class Progress:
    """Distance driven along the track centerline (in laps), counting forward progress only."""

    def __init__(self, track):
        self.track = track
        self.n = len(track)
        seg = np.hypot(*(np.roll(track, -1, 0) - track).T)
        self.length = float(seg.sum())
        self.last = None
        self.laps = 0.0                          # cumulative forward progress, in laps

    def update(self, x, y):
        idx = int(np.argmin(np.hypot(self.track[:, 0] - x, self.track[:, 1] - y)))
        if self.last is None:
            self.last = idx
            return self.laps
        delta = (idx - self.last + self.n // 2) % self.n - self.n // 2   # wrapped index change
        self.last = idx
        self.laps += delta / self.n              # backward moves subtract, forward moves add
        return self.laps


class ProgressLogger(Node):
    def __init__(self):
        super().__init__('progress_logger')
        self.declare_parameter('label', 'run')
        self.declare_parameter('waypoints', '/sim_ws/src/ftg_racer/waypoints/track.csv')
        self.declare_parameter('out', '/sim_ws/src/ftg_racer/results/progress.csv')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.prog = Progress(load_track(self.get_parameter('waypoints').value))
        self.best = 0.0
        self.pos = (0.0, 0.0)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.get_logger().info(f'track length {self.prog.length:.1f} m, '
                               'press Ctrl+C at the end of the run to save the result')

    def on_odom(self, msg: Odometry):
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.best = max(self.best, self.prog.update(*self.pos))

    def save(self):
        out = self.get_parameter('out').value
        os.makedirs(os.path.dirname(out), exist_ok=True)
        new = not os.path.exists(out)
        with open(out, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['label', 'best_progress_laps', 'best_progress_m', 'end_x', 'end_y'])
            w.writerow([self.get_parameter('label').value, f'{self.best:.3f}',
                        f'{self.best * self.prog.length:.1f}',
                        f'{self.pos[0]:.1f}', f'{self.pos[1]:.1f}'])
        self.get_logger().info(
            f'saved: best progress {self.best:.2f} laps ({self.best * self.prog.length:.1f} m), '
            f'ended at x {self.pos[0]:.1f} y {self.pos[1]:.1f}')


def main(args=None):
    rclpy.init(args=args)
    node = ProgressLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()