#!/usr/bin/env python3
"""
map_processor_node: runs your MapProcessor class on the live Gazebo/SLAM map.

  ros2 run saranyu_maze_sim map_processor_node.py

It does not fly the drone. It is a test harness that lets you check the class
in the simulation before a planner is built on top of it.

Inputs
  /map             nav_msgs/OccupancyGrid     SLAM Toolbox or Nav2 map_server
  /odom + TF       drone position in the map frame (TF map -> base_link)
  /clicked_point   geometry_msgs/PointStamped RViz "Publish Point" tool

Outputs
  /map_processor/classified  nav_msgs/OccupancyGrid  0 free, 100 occupied, -1 unknown,
                                                     exactly as MapProcessor sees it
  /map_processor/markers     visualization_msgs/MarkerArray  clicked cell + drone cell
  log                                               map summary, drone cell, clicked cell

Parameters
  occupied_threshold  65   passed to MapProcessor
  report_period       2.0  seconds between drone-cell log lines
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

from map_processor import MapProcessor   # installed next to this script
from saranyu_pose import MapPose

COLORS = {'free': (0.1, 0.8, 0.2), 'occupied': (0.9, 0.1, 0.1), 'unknown': (0.6, 0.6, 0.6)}


class MapProcessorNode(Node):

    def __init__(self):
        super().__init__('map_processor_node')
        threshold = int(self.declare_parameter('occupied_threshold', 65).value)
        period = float(self.declare_parameter('report_period', 2.0).value)

        self.mp = MapProcessor(occupied_threshold=threshold)
        self.clicked = None

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.where = MapPose(self)          # drone pose in the map frame (TF map -> base_link)
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)

        self.pub_grid = self.create_publisher(OccupancyGrid, '/map_processor/classified', map_qos)
        self.pub_markers = self.create_publisher(MarkerArray, '/map_processor/markers', 10)
        self.create_timer(period, self.report)
        self.get_logger().info(
            f'Waiting for /map (occupied_threshold={threshold}). '
            'Use RViz "Publish Point" to query any cell.')

    # ------------------------------------------------------------- helpers
    def cell_state(self, gx, gy):
        if self.mp.occupied_mask[gy, gx]:
            return 'occupied'
        if self.mp.unknown_mask[gy, gx]:
            return 'unknown'
        return 'free'

    def lookup(self, x, y):
        """world -> (cell, state, cell-centre) using MapProcessor."""
        cell = self.mp.world_to_grid(x, y)
        if cell is None:
            return None, 'outside map', None
        return cell, self.cell_state(*cell), self.mp.grid_to_world(*cell)

    # ------------------------------------------------------------- callbacks
    def on_map(self, msg):
        try:
            self.mp.update(msg)
        except ValueError as e:
            self.get_logger().error(f'MapProcessor rejected the map: {e}')
            return
        s = self.mp.get_map_summary()
        self.get_logger().info(
            f"Map {s['width']}x{s['height']} @ {s['resolution']:.3f} m, frame '{s['frame_id']}': "
            f"free {s['free_cells']}, occupied {s['occupied_cells']}, "
            f"unknown {s['unknown_cells']} of {s['total_cells']}",
            throttle_duration_sec=5.0)

        out = OccupancyGrid()
        out.header = msg.header
        out.info = msg.info
        grid = self.mp.occupancy.copy()
        grid[self.mp.free_mask] = 0
        grid[self.mp.occupied_mask] = 100
        grid[self.mp.unknown_mask] = -1
        out.data = grid.astype('int8').flatten().tolist()
        self.pub_grid.publish(out)

    def drone_xy(self):
        pose = self.where.get()
        return None if pose is None else pose[:2]

    def on_click(self, msg):
        if not self.mp.ready:
            self.get_logger().warn('No map yet')
            return
        if msg.header.frame_id and msg.header.frame_id != self.mp.frame_id:
            self.get_logger().warn(
                f"Clicked point is in '{msg.header.frame_id}', map is '{self.mp.frame_id}'. "
                'Set the RViz Fixed Frame to map.')
        x, y = msg.point.x, msg.point.y
        cell, state, centre = self.lookup(x, y)
        if cell is None:
            self.get_logger().info(f'Clicked ({x:.2f}, {y:.2f}) -> outside map')
            return
        self.clicked = (cell, state, centre)
        self.get_logger().info(
            f'Clicked ({x:.2f}, {y:.2f}) -> cell {cell} = {state.upper()}, '
            f'cell centre ({centre[0]:.3f}, {centre[1]:.3f})')
        self.publish_markers()

    def report(self):
        drone = self.drone_xy()
        if not self.mp.ready or drone is None:
            return
        cell, state, _ = self.lookup(*drone)
        self.get_logger().info(
            f'Drone at ({drone[0]:.2f}, {drone[1]:.2f}) -> cell {cell} = {state}')
        self.publish_markers()

    def publish_markers(self):
        arr = MarkerArray()
        items = []
        if self.clicked:
            items.append(('clicked', *self.clicked))
        drone = self.drone_xy()
        if drone is not None and self.mp.ready:
            cell, state, centre = self.lookup(*drone)
            if cell is not None:
                items.append(('drone', cell, state, centre))
        stamp = self.get_clock().now().to_msg()
        frame = self.mp.frame_id or 'map'
        r = self.mp.resolution
        for i, (ns, cell, state, centre) in enumerate(items):
            rgb = COLORS[state]
            # 1) the exact cell (resolution-sized square)
            # 2) a 0.6 m ring around it so it is visible at normal zoom
            # 3) a text label: name, cell index, state
            for k, (mtype, sx, sy, sz, z, alpha) in enumerate([
                    (Marker.CUBE, r, r, 0.02, 0.05, 1.0),
                    (Marker.CYLINDER, 0.6, 0.6, 0.02, 0.03, 0.35),
                    (Marker.TEXT_VIEW_FACING, 0.0, 0.0, 0.45, 0.8, 1.0)]):
                m = Marker()
                m.header.frame_id = frame
                m.header.stamp = stamp
                m.ns, m.id, m.type, m.action = ns, i * 10 + k, mtype, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = centre[0], centre[1], z
                m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
                m.color.r, m.color.g, m.color.b = rgb
                m.color.a = alpha
                if mtype == Marker.TEXT_VIEW_FACING:
                    m.color.r = m.color.g = m.color.b = 1.0
                    m.text = f'{ns} {cell} {state}'
                arr.markers.append(m)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = MapProcessorNode()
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
