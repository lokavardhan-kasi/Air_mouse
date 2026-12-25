#!/usr/bin/env python3
"""
planner_harness: test any path-planning algorithm (a plain Python file) in the Gazebo sim.

  ros2 run saranyu_maze_sim planner_harness.py --ros-args -p algorithm:=astar
  # then click "2D Goal Pose" in RViz; switch algorithm any time:
  ros2 param set /planner_harness algorithm dijkstra

Algorithms live in ~/saranyu_algorithms (one .py file each, no ROS needed). On first
run the examples (astar.py, dijkstra.py, template_algorithm.py) are copied there.
A file is re-loaded automatically when you save changes; no rebuild, no restart.

Algorithm contract (see template_algorithm.py):
    NAME = "My planner"            # optional label for logs/CSV
    MODE = "goal"                  # or "coverage" (no goal; started with /saranyu/run)
    def plan(problem):             # -> list of (gx, gy) grid cells, start to goal
        ...
  `problem` gives: costmap (uint8, 254 wall .. 0 free, 255 unknown), map (your
  MapProcessor), start / goal cells and metres, resolution, allow_unknown,
  arena_grid (15x15), params (dict), stats (dict you can fill), and helpers
  is_traversable(), cell_cost(), neighbors8(), grid_to_world(), world_to_grid().

For every run the harness:
  1. builds the cost map from /map (robot radius 0.30 m + 0.5 m fence),
  2. times plan(), checks the path never enters a wall / inscribed cell,
  3. smooths it (line-of-sight shortcuts that stay out of the high-cost band),
  4. flies it (pure pursuit on /cmd_vel; the virtual fence still applies),
  5. replans if the growing SLAM map shows the remaining path is blocked,
  6. appends a row to ~/saranyu_algorithms/results.csv.

Topics
  sub  /map /odom /goal_pose (RViz 2D Goal Pose)  /saranyu/run  /saranyu/cancel (std_msgs/Empty)
       /saranyu/fence_state
  pub  /cmd_vel  /saranyu/path_raw  /saranyu/path  /saranyu/planner_status
"""

import csv
import importlib.util
import json
import math
import os
import shutil
import time
from datetime import datetime

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Empty, String

from map_processor import MapProcessor
from saranyu_pose import MapPose
import saranyu_layers as layers

SQRT2 = math.sqrt(2.0)
CSV_FIELDS = ['time', 'algorithm', 'file', 'mode', 'result', 'start_x', 'start_y', 'goal_x', 'goal_y',
              'plan_ms', 'raw_points', 'raw_length_m', 'smooth_length_m', 'min_clearance_m',
              'mean_cost', 'invalid_cells', 'replans', 'flight_time_s', 'fence_stops', 'stats']


class PlanningProblem:
    """Everything an algorithm needs. Grid convention: costmap[gy, gx] (row = y)."""

    def __init__(self, costmap, mp, start, goal, start_xy, goal_xy, allow_unknown,
                 arena_grid, params):
        self.costmap = costmap
        self.map = mp
        self.start = start
        self.goal = goal
        self.start_xy = start_xy
        self.goal_xy = goal_xy
        self.resolution = mp.resolution
        self.width = mp.width
        self.height = mp.height
        self.allow_unknown = allow_unknown
        self.lethal = layers.INSCRIBED          # cells >= 253 are not traversable
        self.arena_grid = arena_grid
        self.params = params
        self.stats = {}

    def in_bounds(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.height

    def is_traversable(self, gx, gy):
        if not self.in_bounds(gx, gy):
            return False
        c = int(self.costmap[gy, gx])
        if c == layers.UNKNOWN:
            return self.allow_unknown
        return c < self.lethal

    def cell_cost(self, gx, gy):
        """0..252 for traversable cells (unknown counts as 0 when allowed)."""
        c = int(self.costmap[gy, gx])
        return 0 if c == layers.UNKNOWN else c

    def neighbors8(self, gx, gy):
        """Traversable 8-connected neighbours as (nx, ny, step_length_in_cells)."""
        for dx, dy, step in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                             (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)):
            nx, ny = gx + dx, gy + dy
            if self.is_traversable(nx, ny):
                if dx and dy and not (self.is_traversable(gx + dx, gy) and
                                      self.is_traversable(gx, gy + dy)):
                    continue                    # no corner cutting
                yield nx, ny, step

    def grid_to_world(self, gx, gy):
        return self.map.grid_to_world(gx, gy)

    def world_to_grid(self, x, y):
        return self.map.world_to_grid(x, y)


def bresenham(x0, y0, x1, y1):
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx + dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            return
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


def nearest_traversable(cost, cell, allow_unknown, max_r):
    """Closest cell (Euclidean) to `cell` whose cost is below INSCRIBED, within max_r cells."""
    h, w = cost.shape
    gx, gy = cell

    def ok(x, y):
        if not (0 <= x < w and 0 <= y < h):
            return False
        c = int(cost[y, x])
        return allow_unknown if c == layers.UNKNOWN else c < layers.INSCRIBED

    if ok(gx, gy):
        return cell
    best, best_d = None, None
    for dy in range(-max_r, max_r + 1):
        for dx in range(-max_r, max_r + 1):
            d = dx * dx + dy * dy
            if d <= max_r * max_r and (best_d is None or d < best_d) and ok(gx + dx, gy + dy):
                best, best_d = (gx + dx, gy + dy), d
    return best


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PlannerHarness(Node):

    def __init__(self):
        super().__init__('planner_harness')
        p = lambda n, v: self.declare_parameter(n, v)  # noqa: E731
        p('algorithm', 'astar')
        p('algorithms_dir', os.path.expanduser('~/saranyu_algorithms'))
        p('algo_params', '{}')
        p('allow_unknown', True)
        p('smooth', True)
        p('smooth_max_cost', 200)
        p('fly', True)
        p('speed', 0.5)
        p('lookahead', 0.5)
        p('goal_tolerance', 0.2)
        p('face_travel', True)
        p('robot_radius', 0.30)
        p('fence_distance', 0.5)
        p('replan_on_block', True)
        self.dir = self.get_parameter('algorithms_dir').value
        self.csv_path = os.path.join(self.dir, 'results.csv')
        self.install_examples()

        self.mp = MapProcessor()
        self.cost = None
        self.dist = None
        self.pose = None
        self.fence_state = 'clear'
        self.modules = {}
        self.run = None                      # active run record
        self.path_world = []
        self.path_cells = []
        self.progress = 0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.where = MapPose(self)       # drone pose in the map frame (TF map -> base_link)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(Empty, '/saranyu/run', self.on_run, 10)
        self.create_subscription(Empty, '/saranyu/cancel', self.on_cancel, 10)
        self.create_subscription(String, '/saranyu/fence_state', self.on_fence, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_raw = self.create_publisher(Path, '/saranyu/path_raw', latched)
        self.pub_path = self.create_publisher(Path, '/saranyu/path', latched)
        self.pub_status = self.create_publisher(String, '/saranyu/planner_status', 10)
        self.create_timer(0.05, self.follow)
        self.get_logger().info(
            f"Algorithms folder: {self.dir}  (results -> {self.csv_path})\n"
            f"Active algorithm: {self.get_parameter('algorithm').value}. "
            "Click '2D Goal Pose' in RViz to plan and fly.")

    # ------------------------------------------------------------ setup
    def install_examples(self):
        os.makedirs(self.dir, exist_ok=True)
        try:
            src = os.path.join(get_package_share_directory('saranyu_maze_sim'), 'algorithms')
        except Exception:
            return
        for f in sorted(os.listdir(src)):
            if f.endswith('.py') and not os.path.exists(os.path.join(self.dir, f)):
                shutil.copy(os.path.join(src, f), os.path.join(self.dir, f))
                self.get_logger().info(f'Copied example {f} to {self.dir}')

    def load_algorithm(self, name):
        path = os.path.join(self.dir, name if name.endswith('.py') else name + '.py')
        if not os.path.exists(path):
            raise FileNotFoundError(f'{path} not found')
        mtime = os.path.getmtime(path)
        cached = self.modules.get(path)
        if cached and cached[0] == mtime:
            return cached[1], path
        spec = importlib.util.spec_from_file_location(f'saranyu_algo_{abs(hash(path))}', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        if not hasattr(mod, 'plan'):
            raise AttributeError(f'{path} has no plan(problem) function')
        self.modules[path] = (mtime, mod)
        self.get_logger().info(f'Loaded {os.path.basename(path)}' + (' (reloaded)' if cached else ''))
        return mod, path

    # ------------------------------------------------------------ inputs
    def on_map(self, msg):
        try:
            self.mp.update(msg)
        except ValueError as e:
            self.get_logger().error(f'Map rejected: {e}')
            return
        self.cost, self.dist = layers.build_costmap(
            self.mp, float(self.get_parameter('robot_radius').value),
            float(self.get_parameter('fence_distance').value))
        if self.run and self.get_parameter('replan_on_block').value and self.path_blocked():
            self.get_logger().warn('New map blocks the remaining path: replanning')
            self.run['replans'] += 1
            self.plan_and_start(self.run['goal_xy'], replan=True)


    def on_fence(self, msg):
        if msg.data == 'stop' and self.fence_state != 'stop' and self.run:
            self.run['fence_stops'] += 1
        self.fence_state = msg.data

    def on_goal(self, msg):
        self.plan_and_start((msg.pose.position.x, msg.pose.position.y))

    def on_run(self, _msg):
        self.plan_and_start(None)

    def on_cancel(self, _msg):
        if self.run:
            self.finish('cancelled')

    # ------------------------------------------------------------ planning
    def status(self, text, warn=False):
        if warn:                      # one severity per logging line (rclpy rule)
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.pub_status.publish(String(data=text))

    def plan_and_start(self, goal_xy, replan=False):
        self.pose = self.where.get()
        if self.cost is None or self.pose is None:
            self.status('No map or odometry yet', warn=True)
            return
        name = self.get_parameter('algorithm').value
        try:
            mod, path = self.load_algorithm(name)
        except Exception as e:  # noqa: BLE001
            self.status(f'Cannot load algorithm "{name}": {e}', warn=True)
            return
        mode = getattr(mod, 'MODE', 'goal')
        if mode == 'goal' and goal_xy is None:
            self.status(f'{name} needs a goal: use 2D Goal Pose', warn=True)
            return

        start_xy = self.pose[:2]
        start = self.mp.world_to_grid(*start_xy)
        goal = self.mp.world_to_grid(*goal_xy) if goal_xy is not None else None
        if start is None or (goal_xy is not None and goal is None):
            self.status('Start or goal is outside the map', warn=True)
            return
        allow_unknown = bool(self.get_parameter('allow_unknown').value)
        if goal is not None:
            snapped = nearest_traversable(self.cost, goal, allow_unknown, int(1.0 / self.mp.resolution))
            if snapped is None:
                self.status('Goal is inside an obstacle with no free space within 1 m', warn=True)
                return
            if snapped != goal:
                goal = snapped
                goal_xy = self.mp.grid_to_world(*goal)
                self.get_logger().info(
                    f'Goal was in a wall/fence-inscribed cell: moved to ({goal_xy[0]:.2f}, {goal_xy[1]:.2f})')
        try:
            params = json.loads(self.get_parameter('algo_params').value or '{}')
        except json.JSONDecodeError:
            params = {}
        problem = PlanningProblem(
            self.cost, self.mp, start, goal, start_xy, goal_xy, allow_unknown,
            layers.arena_grid(self.mp), params)

        if not replan:
            if self.run:
                self.finish('replaced')
            self.run = {'algorithm': getattr(mod, 'NAME', name), 'file': os.path.basename(path),
                        'mode': mode, 'start_xy': start_xy, 'goal_xy': goal_xy, 'replans': 0,
                        'fence_stops': 0, 't_fly': None, 'plan_ms': 0.0}

        t0 = time.perf_counter()
        try:
            cells = mod.plan(problem)
        except Exception as e:  # noqa: BLE001
            self.status(f'{name} raised {type(e).__name__}: {e}', warn=True)
            self.finish('error')
            return
        plan_ms = (time.perf_counter() - t0) * 1000.0
        self.run['plan_ms'] += plan_ms
        if not cells:
            self.status(f'{name}: no path found ({plan_ms:.0f} ms)', warn=True)
            self.finish('no_path')
            return

        cells = [(int(c[0]), int(c[1])) for c in cells]
        invalid = sum(1 for c in cells if not problem.is_traversable(*c))
        raw_world = [self.mp.grid_to_world(*c) for c in cells if problem.in_bounds(*c)]
        smooth_cells = self.shortcut(cells, problem) if self.get_parameter('smooth').value else cells
        smooth_world = [self.mp.grid_to_world(*c) for c in smooth_cells]
        if goal_xy is not None:
            smooth_world[-1] = goal_xy
        dense = self.densify([start_xy] + smooth_world[1:], 0.1)

        clear = [float(self.dist[gy, gx]) for gx, gy in self.cells_along(dense)]
        costs = [int(self.cost[gy, gx]) for gx, gy in cells if problem.in_bounds(gx, gy)]
        self.run.update({
            'raw_points': len(cells), 'raw_length_m': path_length(raw_world),
            'smooth_length_m': path_length(dense),
            'min_clearance_m': min(clear) if clear else float('nan'),
            'mean_cost': (sum(c for c in costs if c != 255) / max(1, len([c for c in costs if c != 255]))),
            'invalid_cells': invalid, 'stats': dict(problem.stats)})
        self.path_cells = cells
        self.path_world = dense
        self.progress = 0
        self.publish_path(self.pub_raw, raw_world)
        self.publish_path(self.pub_path, dense)
        self.status(
            f"{self.run['algorithm']}: {len(cells)} cells, {self.run['raw_length_m']:.2f} m raw, "
            f"{self.run['smooth_length_m']:.2f} m smoothed, plan {plan_ms:.0f} ms, "
            f"min clearance {self.run['min_clearance_m']:.2f} m"
            + (f', {invalid} INVALID cells (wall/inscribed)' if invalid else '')
            + (f', stats {problem.stats}' if problem.stats else ''),
            warn=bool(invalid))
        if not self.get_parameter('fly').value:
            self.finish('planned_only')
        elif self.run['t_fly'] is None:
            self.run['t_fly'] = self.get_clock().now()

    def shortcut(self, cells, problem):
        """Greedy line-of-sight shortcuts that stay traversable and below smooth_max_cost."""
        limit = int(self.get_parameter('smooth_max_cost').value)

        def clear(a, b):
            for gx, gy in bresenham(a[0], a[1], b[0], b[1]):
                if not problem.is_traversable(gx, gy):
                    return False
                c = int(self.cost[gy, gx])
                if c != layers.UNKNOWN and c > limit:
                    return False
            return True

        out, i = [cells[0]], 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not clear(cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    @staticmethod
    def densify(points, step):
        out = [points[0]]
        for a, b in zip(points, points[1:]):
            n = max(1, int(math.dist(a, b) / step))
            out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
        return out

    def cells_along(self, pts):
        for x, y in pts:
            c = self.mp.world_to_grid(x, y)
            if c is not None:
                yield c

    def path_blocked(self):
        remaining = self.path_world[self.progress:]
        for gx, gy in self.cells_along(remaining):
            c = int(self.cost[gy, gx])
            if c in (layers.LETHAL, layers.INSCRIBED):
                return True
        return False

    def publish_path(self, pub, pts):
        msg = Path()
        msg.header.frame_id = self.mp.frame_id or 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        pub.publish(msg)

    # ------------------------------------------------------------ following
    def follow(self):
        if not self.run or self.run.get('t_fly') is None or not self.path_world:
            return
        self.pose = self.where.get()
        if self.pose is None:
            return
        x, y, yaw = self.pose
        pts = self.path_world
        goal = pts[-1]
        if math.dist((x, y), goal) < float(self.get_parameter('goal_tolerance').value):
            self.pub_cmd.publish(Twist())
            self.finish('reached')
            return
        # advance progress to the closest point (only forward)
        window = pts[self.progress:self.progress + 40]
        k = min(range(len(window)), key=lambda i: math.dist((x, y), window[i]))
        self.progress += k
        look = float(self.get_parameter('lookahead').value)
        target = goal
        for q in pts[self.progress:]:
            if math.dist((x, y), q) >= look:
                target = q
                break
        dx, dy = target[0] - x, target[1] - y
        d = math.hypot(dx, dy)
        speed = min(float(self.get_parameter('speed').value), 1.2 * math.dist((x, y), goal))
        vxw, vyw = (speed * dx / d, speed * dy / d) if d > 1e-6 else (0.0, 0.0)
        cmd = Twist()
        cmd.linear.x = math.cos(yaw) * vxw + math.sin(yaw) * vyw
        cmd.linear.y = -math.sin(yaw) * vxw + math.cos(yaw) * vyw
        if self.get_parameter('face_travel').value and d > 0.15:
            err = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
            cmd.angular.z = max(-1.0, min(1.0, 1.5 * err))
        self.pub_cmd.publish(cmd)

    def finish(self, result):
        run, self.run = self.run, None
        self.path_world = []
        self.pub_cmd.publish(Twist())
        if not run:
            return
        flight = ((self.get_clock().now() - run['t_fly']).nanoseconds * 1e-9
                  if run.get('t_fly') is not None and result in ('reached', 'cancelled', 'replaced')
                  else float('nan'))
        row = {
            'time': datetime.now().isoformat(timespec='seconds'), 'algorithm': run['algorithm'],
            'file': run['file'], 'mode': run['mode'], 'result': result,
            'start_x': round(run['start_xy'][0], 2), 'start_y': round(run['start_xy'][1], 2),
            'goal_x': round(run['goal_xy'][0], 2) if run['goal_xy'] else '',
            'goal_y': round(run['goal_xy'][1], 2) if run['goal_xy'] else '',
            'plan_ms': round(run['plan_ms'], 1),
            'raw_points': run.get('raw_points', ''), 'raw_length_m': round(run.get('raw_length_m', float('nan')), 2),
            'smooth_length_m': round(run.get('smooth_length_m', float('nan')), 2),
            'min_clearance_m': round(run.get('min_clearance_m', float('nan')), 3),
            'mean_cost': round(run.get('mean_cost', float('nan')), 1),
            'invalid_cells': run.get('invalid_cells', ''), 'replans': run['replans'],
            'flight_time_s': round(flight, 1), 'fence_stops': run['fence_stops'],
            'stats': json.dumps(run.get('stats', {})),
        }
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.status(f"Run {result}: {run['algorithm']}, flight {row['flight_time_s']} s, "
                    f"fence stops {run['fence_stops']}, replans {run['replans']} -> results.csv")


def main():
    rclpy.init()
    node = PlannerHarness()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
