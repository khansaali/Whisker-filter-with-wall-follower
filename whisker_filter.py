import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def whisker_indices(n_beams, angle_min, angle_inc, count, fov_deg):
    """Indices of the lidar beams that act as whiskers (evenly spread over the field of view)."""
    half = math.radians(fov_deg) / 2.0
    angles = np.linspace(-half, half, int(count)) if count > 1 else np.array([0.0])
    idx = np.round((angles - angle_min) / angle_inc).astype(int)
    return np.unique(np.clip(idx, 0, n_beams - 1))


def apply_whiskers(ranges, idx, length):
    """Only whisker beams that 'touch' something within `length` report a range; the rest are inf."""
    out = np.full(len(ranges), np.inf)
    sel = np.asarray(ranges, dtype=float)[idx]
    touch = np.isfinite(sel) & (sel <= length)
    out[idx[touch]] = sel[touch]
    return out


class WhiskerFilter(Node):
    def __init__(self):
        super().__init__('whisker_filter')
        self.declare_parameter('length', 0.7)       # m, whisker length
        self.declare_parameter('count', 9)          # number of whiskers
        self.declare_parameter('fov_deg', 180.0)    # whiskers are spread over this angle
        self.idx = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, '/whisker_scan', 10)

    def on_scan(self, scan: LaserScan):
        if self.idx is None:
            self.idx = whisker_indices(
                len(scan.ranges), scan.angle_min, scan.angle_increment,
                self.get_parameter('count').value, self.get_parameter('fov_deg').value)
            angles = np.degrees(scan.angle_min + self.idx * scan.angle_increment)
            self.get_logger().info(f'{len(self.idx)} whiskers at {np.round(angles).astype(int)} deg')
        out = LaserScan()
        out.header = scan.header
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        out.ranges = apply_whiskers(scan.ranges, self.idx,
                                    self.get_parameter('length').value).tolist()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = WhiskerFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()