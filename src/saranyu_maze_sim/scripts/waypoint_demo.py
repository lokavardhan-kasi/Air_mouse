#!/usr/bin/env python3
"""
waypoint_demo: a stand-in "planner" that proves the sim loop works end to end.

It flies a fixed collision-free route through the maze from the spawn point
(2, 2) to the far corner (22, 26) by publishing /cmd_vel, using /odom.
Replace it with saranyu_planner once this flies cleanly.

  ros2 run saranyu_maze_sim waypoint_demo.py
  ros2 run saranyu_maze_sim waypoint_demo.py --ros-args -p speed:=1.0 \
      -p waypoints:="[2.0, 2.0, 2.0, 10.0, 14.0, 10.0]"
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

# x, y pairs in the map/world frame (metres)
DEFAULT_ROUTE = [2.0, 10.0,
                 14.0, 10.0,
                 14.0, 18.0,
                 22.0, 18.0,
                 22.0, 26.0]


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointDemo(Node):

    def __init__(self):
        super().__init__('saranyu_waypoint_demo')
        flat = list(self.declare_parameter('waypoints', DEFAULT_ROUTE).value)
        self.speed = float(self.declare_parameter('speed', 0.8).value)
        self.tol = float(self.declare_parameter('tolerance', 0.3).value)
        self.kp = float(self.declare_parameter('kp', 0.8).value)
        self.route = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        self.idx = 0
        self.pose = None
        self.airborne = False

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Bool, '/saranyu/airborne', self.on_airborne, 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'Route: {self.route}. Waiting for take-off...')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_airborne(self, msg):
        if msg.data and not self.airborne:
            self.get_logger().info('Airborne, starting route')
        self.airborne = self.airborne or msg.data

    def step(self):
        if self.pose is None or not self.airborne:
            return
        if self.idx >= len(self.route):
            self.pub.publish(Twist())
            return

        x, y, yaw = self.pose
        gx, gy = self.route[self.idx]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < self.tol:
            self.get_logger().info(f'Reached WP{self.idx + 1} ({gx:.1f}, {gy:.1f})')
            self.idx += 1
            if self.idx >= len(self.route):
                self.get_logger().info('Route complete, hovering')
            return

        v = min(self.speed, self.kp * dist)
        vxw, vyw = v * dx / dist, v * dy / dist          # world frame
        cmd = Twist()                                     # -> body frame
        cmd.linear.x = math.cos(yaw) * vxw + math.sin(yaw) * vyw
        cmd.linear.y = -math.sin(yaw) * vxw + math.cos(yaw) * vyw
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = WaypointDemo()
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
