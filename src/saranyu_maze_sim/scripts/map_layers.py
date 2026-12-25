#!/usr/bin/env python3
"""
map_layers: live cost map, local cost map around the drone, and the 15 x 15 arena grid.

Started by maze_sim.launch.py. Uses MapProcessor + saranyu_layers on every /map update.

Publishes
  /saranyu/costmap        nav_msgs/OccupancyGrid  whole map, 254 wall .. 0 free (RViz colour scheme "costmap")
  /saranyu/local_costmap  nav_msgs/OccupancyGrid  local_size x local_size m window around the drone
                          (drone pose from TF map -> base_link, so the window sits on the drone
                          in the map frame even if SLAM shifts map -> odom)
  /saranyu/arena_grid     nav_msgs/OccupancyGrid  1 m boxes: 100 occupied, 0 free, -1 unknown
  /saranyu/arena_labels   visualization_msgs/MarkerArray  box names (A1..O15) coloured by state

Parameters
  robot_radius 0.30   fence_distance 0.5   occupied_threshold 65
  arena_origin_x 0.0  arena_origin_y 0.0   arena_cells 15   cell_size 1.0
  local_size 4.0      local_rate 4.0
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

from map_processor import MapProcessor
from saranyu_pose import MapPose
import saranyu_layers as layers

STATE_RGB = {100: (0.95, 0.2, 0.2), 0: (0.2, 0.85, 0.3), -1: (0.6, 0.6, 0.6)}


class MapLayers(Node):

    def __init__(self):
        super().__init__('map_layers')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.robot_radius = float(p('robot_radius', 0.30))
        self.fence = float(p('fence_distance', 0.5))
        self.origin = (float(p('arena_origin_x', 0.0)), float(p('arena_origin_y', 0.0)))
        self.cells = int(p('arena_cells', 15))
        self.cell_size = float(p('cell_size', 1.0))
        self.local_size = float(p('local_size', 4.0))
        rate = float(p('local_rate', 4.0))
        self.mp = MapProcessor(occupied_threshold=int(p('occupied_threshold', 65)))

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.where = MapPose(self)          # drone pose in the map frame (TF map -> base_link)
        self.pub_cost = self.create_publisher(OccupancyGrid, '/saranyu/costmap', latched)
        self.pub_local = self.create_publisher(OccupancyGrid, '/saranyu/local_costmap', 10)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/saranyu/arena_grid', latched)
        self.pub_labels = self.create_publisher(MarkerArray, '/saranyu/arena_labels', latched)

        self.cost_vis = None
        self.header = None
        self.info = None
        self.last_summary = None
        self.create_timer(1.0 / rate, self.publish_local)
        self.get_logger().info(
            f'Cost map: robot radius {self.robot_radius:.2f} m + fence {self.fence:.2f} m; '
            f'arena grid {self.cells}x{self.cells} boxes of {self.cell_size:.1f} m')

    def on_map(self, msg):
        try:
            self.mp.update(msg)
        except ValueError as e:
            self.get_logger().error(f'Map rejected: {e}')
            return
        cost, _ = layers.build_costmap(self.mp, self.robot_radius, self.fence)
        self.cost_vis = layers.cost_to_occupancy(cost)
        self.header, self.info = msg.header, msg.info

        out = OccupancyGrid()
        out.header, out.info = msg.header, msg.info
        out.data = self.cost_vis.flatten().tolist()
        self.pub_cost.publish(out)

        grid = layers.arena_grid(self.mp, self.origin, self.cells, self.cell_size)
        self.publish_grid(grid, msg.header)

        occupied = [layers.grid_box_name(i, j) for j in range(self.cells)
                    for i in range(self.cells) if grid[j, i] == 100]
        summary = (f'Arena grid: free {int((grid == 0).sum())}, occupied {len(occupied)}, '
                   f'unknown {int((grid == -1).sum())} of {self.cells * self.cells}'
                   + (f' | occupied boxes: {", ".join(occupied)}' if occupied else ''))
        if summary != self.last_summary:
            self.get_logger().info(summary)
            self.last_summary = summary

    def publish_grid(self, grid, header):
        g = OccupancyGrid()
        g.header = header
        g.info.resolution = self.cell_size
        g.info.width = self.cells
        g.info.height = self.cells
        g.info.origin.position.x, g.info.origin.position.y = self.origin
        g.info.origin.orientation.w = 1.0
        g.data = grid.flatten().tolist()
        self.pub_grid.publish(g)

        arr = MarkerArray()
        for j in range(self.cells):
            for i in range(self.cells):
                m = Marker()
                m.header = header
                m.ns, m.id = 'arena_labels', j * self.cells + i
                m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                m.pose.position.x = self.origin[0] + (i + 0.5) * self.cell_size
                m.pose.position.y = self.origin[1] + (j + 0.5) * self.cell_size
                m.pose.position.z = 0.1
                m.pose.orientation.w = 1.0
                m.scale.z = 0.22
                m.color.r, m.color.g, m.color.b = STATE_RGB[int(grid[j, i])]
                m.color.a = 0.9
                m.text = layers.grid_box_name(i, j)
                arr.markers.append(m)
        self.pub_labels.publish(arr)

    def publish_local(self):
        drone = self.where.get()
        if self.cost_vis is None or drone is None:
            return
        info = self.info
        res = info.resolution
        half = int(round(self.local_size / 2 / res))
        cx = int((drone[0] - info.origin.position.x) / res)
        cy = int((drone[1] - info.origin.position.y) / res)
        c0, c1 = max(cx - half, 0), min(cx + half, info.width)
        r0, r1 = max(cy - half, 0), min(cy + half, info.height)
        if c1 <= c0 or r1 <= r0:
            return
        win = self.cost_vis[r0:r1, c0:c1]
        out = OccupancyGrid()
        out.header.frame_id = self.header.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.info.resolution = res
        out.info.width, out.info.height = c1 - c0, r1 - r0
        out.info.origin.position.x = info.origin.position.x + c0 * res
        out.info.origin.position.y = info.origin.position.y + r0 * res
        out.info.origin.position.z = 0.01
        out.info.origin.orientation.w = 1.0
        out.data = np.ascontiguousarray(win).flatten().tolist()
        self.pub_local.publish(out)


def main():
    rclpy.init()
    node = MapLayers()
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
