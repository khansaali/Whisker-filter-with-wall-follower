#!/usr/bin/env python3
"""
ROS 2 Foxy node: log the car's odometry trajectory to CSV.
Run inside the ROS 2 container after sourcing the workspace:
  ros2 run <your_package> trajectory_logger
or:
  python3 trajectory_logger.py --ros-args -p output_file:=/sim_ws/src/ftg_racer/results/trajectory.csv

Subscribes: /ego_racecar/odom
CSV columns: stamp_sec,x,y,yaw
Press Ctrl+C to save and exit.
"""
import csv
import math
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class TrajectoryLogger(Node):
    def __init__(self):
        super().__init__("trajectory_logger")
        self.declare_parameter(
            "output_file",
            "/sim_ws/src/ftg_racer/results/trajectory.csv"
        )
        self.declare_parameter("topic", "/ego_racecar/odom")
        self.output_file = Path(
            self.get_parameter("output_file").value
        ).expanduser()
        self.topic = self.get_parameter("topic").value
        self.rows = []

        self.create_subscription(Odometry, self.topic, self.callback, 20)
        self.get_logger().info(f"Logging {self.topic} to {self.output_file}")

    def callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # Yaw from quaternion
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.rows.append((stamp, p.x, p.y, yaw))

    def save(self):
        self.output_file.parent.mkdir(parents=True, exist_ok=True)
        with self.output_file.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["stamp_sec", "x", "y", "yaw_rad"])
            writer.writerows(self.rows)
        self.get_logger().info(
            f"Saved {len(self.rows)} odometry samples to {self.output_file}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
