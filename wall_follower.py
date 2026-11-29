import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

def wall_follow_command(ranges, angle_min, angle_inc, length, side=1, follow_ratio=0.7,
                        min_follow=0.30, max_follow=0.60, kp=2.0, seek_steer=0.35, front_deg=25.0,
                        max_steer=0.4189):
    """Steering from whisker contacts only (finite range = touching something).

    side = +1 follows the wall on the left (counter-clockwise loops), -1 the wall on the right.
    Returns (steering_angle, mode) with mode in 'follow', 'seek', 'front'.
    """
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + np.arange(len(r)) * angle_inc
    touch = np.isfinite(r)

    front = np.abs(ang) <= math.radians(front_deg)
    wall = touch & ~front & (np.sign(ang) == side)

    wall_dist = None
    if wall.any():                                   # perpendicular distance to the followed wall
        wall_dist = float(np.min(r[wall] * np.abs(np.sin(ang[wall]))))
    front_dist = float(np.min(r[touch & front])) if (touch & front).any() else None

    if wall_dist is None:
        # wall lost (open space or outside corner): turn toward the followed side to find it again
        return side * seek_steer, 'seek'
    if front_dist is not None:
        # something ahead while the wall is still there (inside corner): turn away from the wall
        return -side * max_steer, 'front'

    target = min(max_follow, max(min_follow, follow_ratio * length))
    err = target - wall_dist                         # > 0: too close to the wall
    steer = -side * kp * err
    return float(np.clip(steer, -max_steer, max_steer)), 'follow'

class WhiskerWallFollower(Node):
    def __init__(self):
        super().__init__('whisker_wall_follower')
        self.declare_parameter('scan_topic', '/whisker_scan')
        self.declare_parameter('length', 0.7)         # must match the whisker filter
        self.declare_parameter('side', 1)             # 1 = left wall, -1 = right wall
        self.declare_parameter('speed', 1.0)          # m/s
        self.declare_parameter('corner_speed_ratio', 0.6)
        self.declare_parameter('follow_ratio', 0.7)
        self.declare_parameter('kp', 2.0)
        self.declare_parameter('seek_steer', 0.35)
        self.declare_parameter('front_deg', 25.0)
        self.declare_parameter('max_steering_angle', 0.4189)
        self.count = 0
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

    def on_scan(self, scan: LaserScan):
        p = self.get_parameter
        steer, mode = wall_follow_command(
            scan.ranges, scan.angle_min, scan.angle_increment, p('length').value,
            side=p('side').value, follow_ratio=p('follow_ratio').value, kp=p('kp').value,
            seek_steer=p('seek_steer').value, front_deg=p('front_deg').value,
            max_steer=p('max_steering_angle').value)
        speed = p('speed').value * (1.0 if mode == 'follow' else p('corner_speed_ratio').value)

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.pub.publish(msg)

        self.count += 1
        if self.count % 25 == 0:
            self.get_logger().info(f'mode {mode:6s} steer {steer:5.2f} speed {speed:4.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = WhiskerWallFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()