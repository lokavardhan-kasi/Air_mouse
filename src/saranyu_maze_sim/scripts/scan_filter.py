#!/usr/bin/env python3
"""
scan_filter: /scan_raw (Gazebo) -> /scan (frame "laser") with floor hits removed.

Why
  The RPLIDAR is a 2D scanner fixed to the airframe. A quadrotor tilts to accelerate
  and brake, and the scan plane tilts with it. With the LiDAR 1.1 m above the floor,
  a tilt of only 11 deg makes the beams on the low side hit the floor about 5.5 m away,
  inside the 6 m range. Those floor hits look exactly like wall points: SLAM draws
  walls that do not exist (lines across open corridors), the cost map blocks free
  space, and the virtual fence brakes for nothing. The real drone has the same problem.

What it does
  For every beam it works out, from the drone's current roll, pitch and height
  (/odom), the distance at which that beam would reach the floor (and the ceiling, if
  ceiling_z is set). A return at or beyond ratio x that distance is a floor/ceiling
  hit, so the beam is replaced by +inf ("no return"). Returns closer than that are
  real obstacles and are kept. Level flight removes nothing.

  It also sets header.frame_id = "laser" (Gazebo stamps the scan with its own sensor
  name), which TF, SLAM Toolbox, RViz and the planner expect, as on the real drone.

Topics
  sub /scan_raw  sensor_msgs/LaserScan   from ros_gz_bridge
  sub /odom      nav_msgs/Odometry       attitude + height (ground truth in sim)
  pub /scan      sensor_msgs/LaserScan   filtered, frame "laser"

Parameters
  frame_id "laser"   lidar_z 0.10 (LiDAR above base_link [m])   floor_z 0.0
  ceiling_z -1.0 (disabled; GPU LiDAR does not see the collision-only ceiling)
  ratio 0.92         enabled true
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def floor_hits(ranges, angles, R, base_z, lidar_z=0.10, floor_z=0.0, ceiling_z=-1.0, ratio=0.92):
    """Boolean mask of beams whose return is the floor (or ceiling) given attitude R and height.

    ranges, angles: 1-D arrays (laser frame, angles about z). R: 3x3 base->world rotation.
    """
    dz = R[2, 0] * np.cos(angles) + R[2, 1] * np.sin(angles)     # vertical slope of each beam
    z_l = base_z + R[2, 2] * lidar_z                                 # LiDAR height in the world
    finite = np.isfinite(ranges)
    hit = np.zeros(ranges.shape, dtype=bool)
    down = dz < -1e-4
    h = max(z_l - floor_z, 0.0)
    d_floor = np.full(ranges.shape, np.inf)
    d_floor[down] = h / -dz[down]
    hit |= finite & down & (ranges >= ratio * d_floor)
    if ceiling_z > 0.0:
        up = dz > 1e-4
        d_ceil = np.full(ranges.shape, np.inf)
        d_ceil[up] = max(ceiling_z - z_l, 0.0) / dz[up]
        hit |= finite & up & (ranges >= ratio * d_ceil)
    return hit


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.frame_id = p('frame_id', 'laser')
        self.lidar_z = float(p('lidar_z', 0.10))
        self.floor_z = float(p('floor_z', 0.0))
        self.ceiling_z = float(p('ceiling_z', -1.0))
        self.ratio = float(p('ratio', 0.92))
        self.enabled = bool(p('enabled', True))
        self.R = None
        self.z = None
        self.removed = 0
        self.scans = 0
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)

    def on_odom(self, msg):
        self.R = rotation_matrix(msg.pose.pose.orientation)
        self.z = msg.pose.pose.position.z

    def on_scan(self, msg):
        msg.header.frame_id = self.frame_id
        if self.enabled and self.R is not None:
            r = np.asarray(msg.ranges, dtype=np.float64)
            a = msg.angle_min + np.arange(r.size) * msg.angle_increment
            hit = floor_hits(r, a, self.R, self.z, self.lidar_z, self.floor_z,
                             self.ceiling_z, self.ratio)
            n = int(hit.sum())
            if n:
                r[hit] = math.inf
                msg.ranges = r.astype(np.float32).tolist()
                self.removed += n
        self.scans += 1
        self.pub.publish(msg)

    def report(self):
        if self.removed:
            self.get_logger().info(
                f'Removed {self.removed} floor-hit beams in the last {self.scans} scans '
                '(drone tilted while accelerating/braking)')
        self.removed = self.scans = 0


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
