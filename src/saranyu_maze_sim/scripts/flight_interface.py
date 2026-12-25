#!/usr/bin/env python3
"""
saranyu_flight_interface

Sits between your path planner and the Gazebo multicopter velocity controller,
so the planner can work in 2D exactly as it will on the real drone.

  planner --/cmd_vel (Twist, body frame)--> [this node] --/saranyu/cmd_vel_gz--> Gazebo

What it does:
  * Arms the Gazebo velocity controller (/saranyu/enable = true).
  * Holds altitude at `target_altitude` with a PI loop on /odom z, unless the
    planner commands a non-zero linear.z (then that is passed through and the
    new altitude is held once linear.z returns to 0).
  * Takes off automatically to `target_altitude` after start-up.
  * Hovers in place if /cmd_vel goes silent for `cmd_timeout` seconds
    (0.75 s default, longer than the keyboard auto-repeat delay for teleop).
  * Clamps horizontal speed and yaw rate.
  * Virtual fence (uses /scan): for every obstacle in the drone's path closer than
    robot_radius + fence_distance (0.80 m) the speed *toward that obstacle* is capped, falling to
    zero at robot_radius + stop_margin (0.40 m). Motion along or away from walls is
    kept, so the drone slides around corners and can still fly 1 m corridors.

Topics
  sub  /cmd_vel                  geometry_msgs/Twist   planner command
  sub  /odom                     nav_msgs/Odometry     ground truth from Gazebo
  sub  /saranyu/target_altitude  std_msgs/Float64      change hold altitude (0 = land)
  sub  /scan                     sensor_msgs/LaserScan  for the virtual fence
  pub  /saranyu/cmd_vel_gz       geometry_msgs/Twist   to Gazebo (via ros_gz_bridge)
  pub  /saranyu/enable           std_msgs/Bool         to Gazebo (via ros_gz_bridge)
  pub  /saranyu/airborne         std_msgs/Bool         true once at hold altitude
  pub  /saranyu/fence_state      std_msgs/String       clear | slowing | stop
  pub  /saranyu/fence_markers    visualization_msgs/MarkerArray  body + fence rings
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, String
from visualization_msgs.msg import Marker, MarkerArray

FENCE_RGB = {'clear': (0.2, 0.85, 0.3), 'slowing': (1.0, 0.6, 0.0), 'stop': (1.0, 0.1, 0.1)}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class FlightInterface(Node):

    def __init__(self):
        super().__init__('saranyu_flight_interface')

        self.target_alt = float(self.declare_parameter('target_altitude', 1.0).value)
        self.kp = float(self.declare_parameter('alt_kp', 1.2).value)
        self.ki = float(self.declare_parameter('alt_ki', 0.4).value)
        self.max_vz = float(self.declare_parameter('max_vz', 0.8).value)
        self.max_vxy = float(self.declare_parameter('max_vxy', 1.5).value)
        self.max_wz = float(self.declare_parameter('max_yaw_rate', 1.2).value)
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.75).value)
        rate = float(self.declare_parameter('rate', 50.0).value)
        self.fence_on = bool(self.declare_parameter('fence_enabled', True).value)
        self.body_r = float(self.declare_parameter('robot_radius', 0.30).value)
        self.fence_d = float(self.declare_parameter('fence_distance', 0.5).value)
        self.stop_margin = float(self.declare_parameter('stop_margin', 0.10).value)
        self.band_margin = float(self.declare_parameter('band_margin', 0.05).value)

        self.pub_cmd = self.create_publisher(Twist, '/saranyu/cmd_vel_gz', 10)
        self.pub_enable = self.create_publisher(Bool, '/saranyu/enable', 10)
        self.pub_airborne = self.create_publisher(Bool, '/saranyu/airborne', 10)
        self.pub_fence = self.create_publisher(String, '/saranyu/fence_state', 10)
        self.pub_fence_mk = self.create_publisher(MarkerArray, '/saranyu/fence_markers', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.scan_xy = None
        self.fence_state = 'clear'
        self.fence_nearest = None

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Float64, '/saranyu/target_altitude', self.on_target, 10)

        self.z = None
        self.integ = 0.0
        self.cmd = Twist()
        self.cmd_stamp = None
        self.manual_vz = False
        self.airborne = False
        self.dt = 1.0 / rate

        self.create_timer(1.0, self.send_enable)
        self.create_timer(0.2, self.publish_fence_markers)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(
            f'Flight interface up. Taking off to {self.target_alt:.2f} m. '
            'Publish geometry_msgs/Twist (body frame) on /cmd_vel to fly.')

    # ------------------------------------------------------------------ inputs
    def send_enable(self):
        # Idempotent; repeated so it survives a late bridge/controller start.
        self.pub_enable.publish(Bool(data=True))

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_stamp = self.get_clock().now()

    def on_odom(self, msg):
        self.z = msg.pose.pose.position.z

    def on_target(self, msg):
        self.target_alt = max(0.0, float(msg.data))
        self.integ = 0.0
        self.get_logger().info(f'Hold altitude set to {self.target_alt:.2f} m')

    # ------------------------------------------------------------------ fence
    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + np.arange(r.size, dtype=np.float32) * msg.angle_increment
        ok = np.isfinite(r) & (r >= max(msg.range_min, 0.05)) & (r <= msg.range_max)
        self.scan_xy = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)

    def apply_fence(self, vx, vy):
        """Limit the commanded velocity toward every obstacle inside the fence.

        For each LiDAR point closer than robot_radius + fence_distance (0.80 m) that lies
        in the band the drone sweeps along its commanded direction (or is already inside
        the stop distance), the velocity component pointing at it is capped: full speed at 0.80 m, falling
        linearly to zero at robot_radius + stop_margin (0.40 m). Components along or
        away from the obstacle are kept, so the drone slides along walls and around
        corners instead of freezing in front of them.
        """
        speed = math.hypot(vx, vy)
        self.fence_nearest = None
        if not self.fence_on or self.scan_xy is None or self.scan_xy.size == 0 or speed < 1e-3:
            self.fence_state = 'clear'
            return vx, vy
        stop_d = self.body_r + self.stop_margin
        full_d = self.body_r + self.fence_d
        d = np.hypot(self.scan_xy[:, 0], self.scan_xy[:, 1])
        # only obstacles the drone would actually hit flying this way (inside the band it
        # sweeps along the commanded direction), plus anything already inside stop distance
        ux, uy = vx / speed, vy / speed
        ahead = self.scan_xy[:, 0] * ux + self.scan_xy[:, 1] * uy
        lateral = np.abs(self.scan_xy[:, 0] * uy - self.scan_xy[:, 1] * ux)
        in_path = (ahead > 0.0) & (lateral < self.body_r + self.band_margin)
        near = (d < full_d) & (in_path | (d < stop_d))
        if not near.any():
            self.fence_state = 'clear'
            return vx, vy
        pts, dist = self.scan_xy[near], d[near]
        order = np.argsort(dist)
        v = np.array([vx, vy], dtype=np.float64)
        limited = False
        for _ in range(2):                      # two passes settle corners (two walls)
            for k in order:
                u = pts[k] / max(float(dist[k]), 1e-6)
                toward = float(v @ u)
                if toward <= 0.0:
                    continue
                cap = speed * min(max((float(dist[k]) - stop_d) / (full_d - stop_d), 0.0), 1.0)
                if toward > cap:
                    v -= (toward - cap) * u
                    limited = True
                    if self.fence_nearest is None or dist[k] < self.fence_nearest:
                        self.fence_nearest = float(dist[k])
        out = float(np.hypot(v[0], v[1]))
        if not limited:
            self.fence_state = 'clear'
        elif out < 0.1 * speed:
            self.fence_state = 'stop'
        else:
            self.fence_state = 'slowing'
        return float(v[0]), float(v[1])

    def publish_fence_markers(self):
        self.pub_fence.publish(String(data=self.fence_state))
        rgb = FENCE_RGB[self.fence_state]
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        rings = [('body', self.body_r, (0.3, 0.6, 1.0), 0.45),
                 ('fence', self.body_r + self.fence_d, rgb, 0.25)]
        for k, (ns, radius, col, alpha) in enumerate(rings):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, k, Marker.CYLINDER, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * radius
            m.scale.z = 0.01
            m.color.r, m.color.g, m.color.b = col
            m.color.a = alpha
            arr.markers.append(m)
        t = Marker()
        t.header.frame_id = 'base_link'
        t.header.stamp = stamp
        t.ns, t.id, t.type, t.action = 'fence_text', 2, Marker.TEXT_VIEW_FACING, Marker.ADD
        t.pose.position.z = 0.5
        t.pose.orientation.w = 1.0
        t.scale.z = 0.18
        t.color.r, t.color.g, t.color.b = rgb
        t.color.a = 1.0
        near = f' {self.fence_nearest:.2f} m' if self.fence_nearest is not None else ''
        t.text = f'fence: {self.fence_state}{near}'
        arr.markers.append(t)
        self.pub_fence_mk.publish(arr)

    # ------------------------------------------------------------------ loop
    def step(self):
        out = Twist()
        if self.z is None:
            self.pub_cmd.publish(out)
            return

        now = self.get_clock().now()
        fresh = (self.cmd_stamp is not None and
                 (now - self.cmd_stamp).nanoseconds * 1e-9 < self.cmd_timeout)
        cmd = self.cmd if fresh else Twist()

        # Horizontal + yaw: pass through with limits (hover if stale)
        vx, vy = cmd.linear.x, cmd.linear.y
        speed = math.hypot(vx, vy)
        if speed > self.max_vxy:
            vx, vy = vx * self.max_vxy / speed, vy * self.max_vxy / speed
        vx, vy = self.apply_fence(vx, vy)
        out.linear.x, out.linear.y = vx, vy
        out.angular.z = clamp(cmd.angular.z, -self.max_wz, self.max_wz)

        # Vertical: planner override or PI altitude hold
        if abs(cmd.linear.z) > 1e-3:
            out.linear.z = clamp(cmd.linear.z, -self.max_vz, self.max_vz)
            self.manual_vz = True
        else:
            if self.manual_vz:
                self.target_alt = self.z
                self.integ = 0.0
                self.manual_vz = False
            err = self.target_alt - self.z
            if self.target_alt < 0.05:
                # Landing: descend gently, no integral action near the ground
                self.integ = 0.0
                out.linear.z = -0.3 if self.z > 0.15 else -0.1
            else:
                self.integ = clamp(self.integ + err * self.dt, -0.5, 0.5)
                out.linear.z = clamp(self.kp * err + self.ki * self.integ,
                                     -self.max_vz, self.max_vz)

            if not self.airborne and self.target_alt > 0.05 and abs(err) < 0.1:
                self.airborne = True
                self.get_logger().info(f'Airborne at {self.z:.2f} m, ready for /cmd_vel')

        self.pub_airborne.publish(Bool(data=self.airborne))
        self.pub_cmd.publish(out)


def main():
    rclpy.init()
    node = FlightInterface()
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
