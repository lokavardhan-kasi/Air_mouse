#!/usr/bin/env python3
"""
explorer: autonomous NIDAR AirMouse mission for Saranyu.

Two algorithms work together, both loaded from ONE folder of your own files
(algo_dir, default ~/Documents/saranyu_drone_sim/algorithms; see algo_loader.py for what a file needs):
  * explore_algo (default frontier_explorer.py, FrontierExplorer) decides WHERE to go
    next: frontiers are mapped free cells next to unmapped cells, i.e. the edge of what
    the LiDAR has seen. The nearest reachable frontier cluster inside the arena is the
    next goal (or the one your file's select_frontier() picks).
  * path_algo (default astar.py, AStarPlanner) decides HOW to get there: the shortest
    collision-free path on the grid, to every frontier and finally back home.
  * map_algo (default map_processor.py, MapProcessor) reads /map.
To test another algorithm: put the .py file in the folder and launch with
explore_algo:=<name> or path_algo:=<name>. Nothing to build.

  IDLE -> (mission start) -> EXPLORE -> RETURN_HOME -> LANDING -> DONE

  EXPLORE      repeat: find frontiers -> pick the nearest -> A* path -> fly it -> as soon
               as that frontier has been seen, pick the next one. Frontiers that stay
               unresolved after a visit are skipped. If no frontier is visible but grid
               boxes are still unmapped (e.g. at the launch pad, outside the arena), fly
               toward the nearest unmapped box, planning through unmapped space.
               Ends when all 225 boxes of the 15 x 15 m arena are mapped (or no unmapped
               box is reachable, or after max_explore_time).
  RETURN_HOME  team A* shortest path back to where the mission started, then land.

Start / control (any terminal):
  ros2 topic pub --once /saranyu/mission_start std_msgs/msg/Empty "{}"
  ros2 topic pub --once /saranyu/return_home   std_msgs/msg/Empty "{}"   # skip to return
  ros2 topic pub --once /saranyu/mission_abort std_msgs/msg/Empty "{}"   # stop, hover
Watch it think (second terminal):
  ros2 run saranyu_maze_sim mission_monitor.py

Frames: /map is in the "map" frame, so the drone pose is taken from TF map -> base_link
(saranyu_pose.MapPose), never straight from /odom. Path following sends body-frame
velocities on /cmd_vel to saranyu_flight_interface.

A* input: a True/False obstacle mask from the cost map. Blocked: walls, the drone's
radius (0.30 m), fence cells closer than ~0.36 m to a wall (cost >= block_cost 128)
and every unmapped cell. If that gives no path (a doorway slightly narrower in the map
than in reality) A* runs again with only the drone radius blocked (cost >= 253).

Topics
  sub /map /odom (+TF) /saranyu/airborne /saranyu/fence_state
      /saranyu/mission_start /saranyu/return_home /saranyu/mission_abort
  pub /cmd_vel /saranyu/path (flown) /saranyu/path_raw (A* cells) /saranyu/frontiers
      /saranyu/mission_state /saranyu/mission_status (JSON for mission_monitor.py)
      /saranyu/target_altitude
"""

import json
import math
import os
import time
from collections import deque
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Bool, Empty, Float64, String
from visualization_msgs.msg import Marker, MarkerArray

import traceback

import algo_loader
import map_processor as builtin_map_processor
import team_astar as builtin_astar
from saranyu_pose import MapPose
import saranyu_explore as ex
import saranyu_layers as layers


def pad_map(msg, x0, y0, x1, y1):
    """Return the OccupancyGrid grown with unknown cells (-1) so it covers x0..x1, y0..y1 [m].

    SLAM Toolbox sizes /map to just fit the scan hits and the scan position. At the
    launch pad every wall is north of the drone, so the drone sits on the very edge of
    /map and a few millimetres of drift put it outside, where nothing can be planned.
    Padding keeps the drone, the pad and the whole arena inside the planning grid.
    The map data itself is not changed.
    """
    info = msg.info
    res, w, h = info.resolution, info.width, info.height
    q = info.origin.orientation
    if abs(q.z) > 1e-6 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
        return msg                                     # rotated map: leave it alone
    ox, oy = info.origin.position.x, info.origin.position.y
    left = max(0, int(math.ceil((ox - x0) / res)))
    bottom = max(0, int(math.ceil((oy - y0) / res)))
    right = max(0, int(math.ceil((x1 - (ox + w * res)) / res)))
    top = max(0, int(math.ceil((y1 - (oy + h * res)) / res)))
    if not (left or bottom or right or top):
        return msg
    grid = np.full((h + bottom + top, w + left + right), -1, dtype=np.int8)
    grid[bottom:bottom + h, left:left + w] = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
    origin = SimpleNamespace(position=SimpleNamespace(x=ox - left * res, y=oy - bottom * res),
                             orientation=q)
    return SimpleNamespace(
        header=msg.header, data=grid.ravel(),
        info=SimpleNamespace(width=grid.shape[1], height=grid.shape[0], resolution=res, origin=origin))


class Explorer(Node):

    def __init__(self):
        super().__init__('saranyu_explorer')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.block_cost = int(p('block_cost', 128))
        self.min_size = int(p('frontier_min_size', 8))
        self.bounds = tuple(float(v) for v in p('explore_bounds', [0.0, 0.0, 15.0, 15.0]))
        self.speed = float(p('speed', 0.5))
        self.lookahead = float(p('lookahead', 0.3))
        self.goal_tol = float(p('goal_tolerance', 0.25))
        self.home_tol = float(p('home_tolerance', 0.2))
        self.autostart = bool(p('autostart', False))
        self.land = bool(p('land_at_home', True))
        self.max_explore = float(p('max_explore_time', 1500.0))
        self.radius = float(p('robot_radius', 0.30))
        self.fence = float(p('fence_distance', 0.5))
        self.face_travel = bool(p('face_travel', True))
        self.done_checks = int(p('done_checks', 3))
        self.complete_ratio = float(p('complete_ratio', 1.0))
        self.min_explore = float(p('min_explore_time', 30.0))
        self.box_retry = float(p('box_retry_time', 20.0))
        self.box_max_fail = int(p('box_max_failures', 3))
        self.map_margin = float(p('map_margin', 2.0))
        self.stuck_time = float(p('stuck_time', 4.0))
        self.progress_time = float(p('progress_time', 12.0))
        self.algo_dir = os.path.expanduser(p('algo_dir', '~/Documents/saranyu_drone_sim/algorithms'))
        self.algos = self.load_algorithms(p('explore_algo', 'frontier_explorer'),
                                          p('path_algo', 'astar'), p('map_algo', 'map_processor'))
        self.where = MapPose(self)
        self.cost = None
        self.blocked = None         # A* mask, full clearance (cost >= block_cost) + unknown
        self.blocked_min = None     # A* mask, drone radius only (cost >= 253) + unknown
        self.pose = None            # (x, y, yaw) in the map frame
        self.airborne = False
        self.fence_state = 'clear'
        self.state = 'IDLE'
        self.home = None
        self.path, self.path_cells = [], []
        self.progress = 0
        self.target = None          # (cell, world)
        self.target_kind = None     # 'frontier' | 'box' | 'home'
        self.target_box = None      # (i, j) when flying toward an unmapped grid box
        self.blacklist = []
        self.box_blacklist = {}     # (i, j) -> (failures, time of last failure)
        self.empty_checks = 0
        self.t_start = None
        self.t_state = 0.0
        self.t_stop = None
        self.best_goal_dist = None
        self.t_progress = None
        self.fail_reason = ''
        self.stats = {'goals': 0, 'skipped': 0, 'distance': 0.0, 'plans': 0, 'replans': 0, 'stuck': 0}
        self.last_xy = None
        self.last_plan = {}
        self.last_frontiers = {}
        self.events = deque(maxlen=12)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Bool, '/saranyu/airborne', self.on_airborne, 10)
        self.create_subscription(String, '/saranyu/fence_state', self.on_fence, 10)
        self.create_subscription(Empty, '/saranyu/mission_start', self.on_start, 10)
        self.create_subscription(Empty, '/saranyu/return_home', self.on_return, 10)
        self.create_subscription(Empty, '/saranyu/mission_abort', self.on_abort, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_path = self.create_publisher(Path, '/saranyu/path', latched)
        self.pub_raw = self.create_publisher(Path, '/saranyu/path_raw', latched)
        self.pub_front = self.create_publisher(MarkerArray, '/saranyu/frontiers', 10)
        self.pub_state = self.create_publisher(String, '/saranyu/mission_state', latched)
        self.pub_status = self.create_publisher(String, '/saranyu/mission_status', 10)
        self.pub_alt = self.create_publisher(Float64, '/saranyu/target_altitude', 10)
        self.create_timer(0.5, self.decide)
        self.create_timer(0.05, self.follow)
        self.create_timer(0.5, self.publish_status)
        self.set_state('IDLE')
        self.get_logger().info(
            'Explorer ready (frontier exploration + team A*). Start the mission with:\n'
            '  ros2 topic pub --once /saranyu/mission_start std_msgs/msg/Empty "{}"\n'
            'Watch the planner in another terminal:  ros2 run saranyu_maze_sim mission_monitor.py'
            + ('\n(autostart is on: starting once airborne)' if self.autostart else ''))

    # ================================================================ helpers
    def now(self):
        """Seconds on the ROS clock (Gazebo sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text, warn=False):
        # rclpy allows only ONE severity per logging line, so INFO and WARNING need
        # separate calls (one line for both raised "Logger severity cannot be changed").
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        t = self.now() - self.t_start if self.t_start is not None else 0.0
        self.events.append(f'{t:6.1f}s  {text}')

    def set_state(self, s, note=''):
        self.state = s
        self.t_state = self.now()
        self.pub_state.publish(String(data=s + (f': {note}' if note else '')))
        if s != 'IDLE' or note:
            self.event(f'[{s}] {note}')

    def load_algorithms(self, explore_name, path_name, map_name):
        """Load the three algorithm files from algo_dir (package copies as fallback)."""
        info = {'folder': self.algo_dir}
        log = self.get_logger()
        # map processor
        try:
            mod, path = algo_loader.load_module(self.algo_dir, map_name)
            cls = algo_loader.map_processor_class(mod)
            info['map'] = f'{os.path.basename(path)} ({cls.__name__})'
        except Exception as e:  # noqa: BLE001
            cls = builtin_map_processor.MapProcessor
            info['map'] = 'package map_processor.py (MapProcessor)'
            log.warning(f'map_algo "{map_name}": {e}. Using the package copy.')
        self.mp = cls()
        # path planner (A*)
        try:
            mod, path = algo_loader.load_module(self.algo_dir, path_name)
            self.plan_fn, name = algo_loader.path_planner(mod)
            info['path'] = f'{os.path.basename(path)} ({name}.plan)'
        except Exception as e:  # noqa: BLE001
            self.plan_fn = builtin_astar.AStarPlanner(allow_diagonal=True).plan
            info['path'] = 'package team_astar.py (AStarPlanner.plan)'
            log.warning(f'path_algo "{path_name}": {e}. Using the package team A*.')
        # frontier exploration
        try:
            mod, path = algo_loader.load_module(self.algo_dir, explore_name)
            self.find_frontiers, self.select_frontier, name = algo_loader.frontier_finder(mod, self.min_size)
            info['explore'] = f'{os.path.basename(path)} ({name}.find_frontiers)'
        except Exception as e:  # noqa: BLE001
            self.find_frontiers, self.select_frontier = self.builtin_frontiers, None
            info['explore'] = 'package saranyu_explore.py (built-in frontiers)'
            log.warning(f'explore_algo "{explore_name}": {e}. Using the built-in frontier detection.')
        log.info(f"Algorithms from {self.algo_dir}:\n  exploration : {info['explore']}"
                 f"\n  path (A*)   : {info['path']}\n  map         : {info['map']}")
        return info

    def builtin_frontiers(self, free, unknown, inflated=None):
        """Fallback frontier detection (same contract as FrontierExplorer.find_frontiers)."""
        nb = np.zeros_like(unknown)
        nb[1:, :] |= unknown[:-1, :]
        nb[:-1, :] |= unknown[1:, :]
        nb[:, 1:] |= unknown[:, :-1]
        nb[:, :-1] |= unknown[:, 1:]
        front = free & nb & (~inflated if inflated is not None else True)
        return front, [{'cells': g, 'size': len(g)} for g in ex.cluster(front, self.min_size)]

    def algo_error(self, what):
        """A plugged-in algorithm raised: log the traceback, keep the mission alive."""
        self.get_logger().error(f'{what} raised an exception (mission continues):\n{traceback.format_exc()}',
                                throttle_duration_sec=5.0)

    def update_pose(self):
        pose = self.where.get()
        if pose is None:
            return False
        self.pose = pose
        if self.last_xy is not None and self.state in ('EXPLORE', 'RETURN_HOME'):
            self.stats['distance'] += math.dist(self.last_xy, pose[:2])
        self.last_xy = pose[:2]
        return True

    def mask(self, block_cost, unknown_ok=False):
        """Obstacle mask for AStarPlanner: True = blocked. Unless unknown_ok, every
        unmapped cell is blocked too (also those next to walls that the cost map gives
        a fence value, otherwise A* can cut round the end of a partly mapped wall)."""
        blocked = ex.obstacle_mask(self.cost, block_cost, block_unknown=not unknown_ok)
        if not unknown_ok:
            blocked |= self.mp.unknown_mask
        return blocked

    def plan(self, goal_cell, kind, unknown_ok=False):
        """Team A* from the drone to goal_cell. Returns a list of (x, y) [m] or None.

        Try 1: full clearance (cost >= block_cost blocked). Try 2, only if try 1 finds
        nothing: the drone radius only (cost >= 253). unknown_ok lets the path cross
        unmapped space (approach from the launch pad, return fallback).
        The result (or the reason for failure) is kept in self.last_plan for the monitor.
        """
        self.stats['plans'] += 1
        rec = {'kind': kind, 'ok': False, 'unknown_ok': unknown_ok, 'goal_cell': goal_cell}
        self.last_plan = rec
        if goal_cell is None:
            self.fail_reason = rec['reason'] = 'goal outside the map'
            return None
        here = self.mp.world_to_grid(*self.pose[:2])
        if here is None:
            self.fail_reason = rec['reason'] = 'drone outside the map'
            return None
        res = self.mp.resolution
        for bc in (self.block_cost, layers.INSCRIBED):
            blocked = self.mask(bc, unknown_ok)
            start = ex.nearest_free(blocked, here, int(0.6 / res))
            goal = ex.nearest_free(blocked, goal_cell, int(0.3 / res))
            if start is None:
                self.fail_reason = rec['reason'] = f'no free cell within 0.6 m of the drone (cost >= {bc})'
                continue
            if goal is None:
                self.fail_reason = rec['reason'] = f'goal cell blocked (cost >= {bc})'
                continue
            t0 = time.perf_counter()
            try:
                cells = self.plan_fn(blocked, start, goal)
                cells = [(int(c[0]), int(c[1])) for c in cells] if cells else None
            except Exception:  # noqa: BLE001
                self.algo_error(f"path_algo ({self.algos['path']})")
                cells = None
            ms = (time.perf_counter() - t0) * 1000.0
            if not cells:
                self.fail_reason = rec['reason'] = f'A* found no path (cost >= {bc})'
                continue
            # Straight-line shortcuts between A* cells, allowed only through cells that the
            # same A* mask leaves free, so the smoothed path keeps the A* wall clearance.
            short = ex.shortcut(cells, blocked)
            pts = ex.densify([self.pose[:2]] + [self.mp.grid_to_world(*c) for c in short[1:]], 0.1)
            raw_m = ex.path_length([self.mp.grid_to_world(*c) for c in cells])
            clearance = 'full (0.36 m)' if bc == self.block_cost else f'radius only ({self.radius:.2f} m)'
            rec.update(ok=True, reason='', cells=len(cells), waypoints=len(short), raw_m=round(raw_m, 2),
                       flown_m=round(ex.path_length(pts), 2), ms=round(ms, 1), clearance=clearance,
                       start=start, goal=goal)
            self.fail_reason = ''
            self.path_cells = [self.mp.grid_to_world(*c) for c in cells]
            return pts
        return None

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

    def path_left(self):
        """Metres still to fly: drone -> nearest path point -> along the path to the end."""
        if not self.path or self.pose is None:
            return 0.0
        rest = self.path[self.progress:]
        return math.dist(self.pose[:2], rest[0]) + ex.path_length(rest)

    def set_path(self, pts):
        self.path = pts
        self.progress = 0
        self.t_stop = None
        self.best_goal_dist = self.path_left() if pts else None
        self.t_progress = self.now()
        self.publish_path(self.pub_path, pts)
        self.publish_path(self.pub_raw, self.path_cells)

    def clear_path(self):
        self.path = []
        self.pub_cmd.publish(Twist())

    def arena_boxes(self):
        n = int(round(self.bounds[2] - self.bounds[0]))
        return layers.arena_grid(self.mp, (self.bounds[0], self.bounds[1]), n)

    def target_resolved(self):
        """Frontier target: no unknown cell left within ~0.3 m. Box target: box mapped."""
        if self.target_box is not None:
            i, j = self.target_box
            return int(self.arena_boxes()[j, i]) != -1
        c = self.mp.world_to_grid(*self.target[1])     # world -> cell now (the grid can grow)
        if c is None:
            return False
        gx, gy = c
        r = 6
        win = self.mp.unknown_mask[max(0, gy - r):gy + r + 1, max(0, gx - r):gx + r + 1]
        return not win.any()

    def explored_boxes(self):
        g = self.arena_boxes()
        return int((g != -1).sum()), g.size

    # ================================================================ inputs
    def on_map(self, msg):
        # Planning grid = /map grown to cover the arena, the drone and home (+ margin).
        m = self.map_margin
        x0, y0, x1, y1 = self.bounds[0] - m, self.bounds[1] - m, self.bounds[2] + m, self.bounds[3] + m
        for q in (self.pose, self.home):
            if q is not None:
                x0, y0 = min(x0, q[0] - m), min(y0, q[1] - m)
                x1, y1 = max(x1, q[0] + m), max(y1, q[1] + m)
        try:
            self.mp.update(pad_map(msg, x0, y0, x1, y1))
        except ValueError as e:
            self.get_logger().error(f'Map rejected: {e}')
            return
        self.cost, _ = layers.build_costmap(self.mp, self.radius, self.fence)
        self.blocked = self.mask(self.block_cost)
        self.blocked_min = self.mask(layers.INSCRIBED)
        if self.path and self.state in ('EXPLORE', 'RETURN_HOME'):
            for x, y in self.path[self.progress::2]:
                c = self.mp.world_to_grid(x, y)
                if c is not None and self.cost[c[1], c[0]] >= layers.INSCRIBED \
                        and self.cost[c[1], c[0]] != layers.UNKNOWN:
                    self.stats['replans'] += 1
                    self.event('Newly mapped wall crosses the path: replanning')
                    self.clear_path()
                    break

    def on_airborne(self, msg):
        self.airborne = msg.data

    def on_fence(self, msg):
        self.fence_state = msg.data

    def on_start(self, _msg):
        if self.state not in ('IDLE', 'DONE', 'ABORTED'):
            self.get_logger().warn(f'Mission already running ({self.state})')
            return
        if not self.update_pose() or self.cost is None:
            self.get_logger().warn('No pose or map yet: is the simulation running?')
            return
        self.home = self.pose[:2]
        self.blacklist, self.path, self.target, self.target_box = [], [], None, None
        self.box_blacklist = {}
        self.empty_checks = 0
        self.stats = {'goals': 0, 'skipped': 0, 'distance': 0.0, 'plans': 0, 'replans': 0, 'stuck': 0}
        self.t_start = self.now()
        self.events.clear()
        if not self.airborne:
            self.pub_alt.publish(Float64(data=1.0))
        self.set_state('EXPLORE', f'home set to ({self.home[0]:.2f}, {self.home[1]:.2f}) '
                                  f'[pose from {self.where.source}]')

    def on_return(self, _msg):
        if self.home is None:
            self.get_logger().warn('No mission started, home unknown')
            return
        self.clear_path()
        self.target, self.target_box = None, None
        self.set_state('RETURN_HOME', 'requested')

    def on_abort(self, _msg):
        self.clear_path()
        self.target = None
        self.set_state('ABORTED', 'hovering in place')

    # ================================================================ mission logic
    def decide(self):
        if self.cost is None or not self.update_pose():
            return
        if self.state == 'IDLE':
            if self.autostart and self.airborne:
                self.on_start(None)
            return
        if self.state in ('EXPLORE', 'RETURN_HOME'):
            self.check_stuck()
        if self.state == 'EXPLORE':
            self.explore_step()
        elif self.state == 'RETURN_HOME':
            self.return_step()
        elif self.state == 'LANDING':
            if self.now() - self.t_state > 6.0:
                el = self.now() - self.t_start
                self.set_state('DONE', f"mission complete in {el / 60:.1f} min, flown "
                               f"{self.stats['distance']:.1f} m, {self.stats['goals']} frontier goals")
        self.publish_markers()

    def check_stuck(self):
        """Give up the current goal if the fence has held the drone for stuck_time, or the
        distance still to fly ALONG the path has not shrunk by 0.1 m in progress_time.
        (Along the path, not straight-line: in a maze the route often leads away from
        the goal before it comes back.)"""
        if not self.path:
            self.t_stop = None
            return
        now = self.now()
        why = None
        if self.fence_state == 'stop':
            self.t_stop = self.t_stop or now
            if now - self.t_stop > self.stuck_time:
                why = f'fence has stopped the drone for {self.stuck_time:.0f} s'
        else:
            self.t_stop = None
        d = self.path_left()
        if self.best_goal_dist is None or d < self.best_goal_dist - 0.1:
            self.best_goal_dist, self.t_progress = d, now
        elif now - self.t_progress > self.progress_time:
            why = f'no progress for {self.progress_time:.0f} s'
        if why is None:
            return
        self.stats['stuck'] += 1
        self.event(f'Stuck ({why}): dropping this goal and replanning', warn=True)
        if self.state == 'EXPLORE' and self.target is not None:
            if self.target_box is not None:
                self.box_failed(self.target_box)
            else:
                self.blacklist.append(self.target[1])
            self.stats['skipped'] += 1
        self.clear_path()
        self.target, self.target_box = None, None

    def explore_step(self):
        if not self.airborne:
            return
        if self.now() - self.t_start > self.max_explore:
            self.clear_path()
            self.target, self.target_box = None, None
            self.set_state('RETURN_HOME', f'time limit {self.max_explore / 60:.0f} min reached')
            return

        cands = self.frontier_candidates()
        flying_to_box = self.target_box is not None
        if self.target and self.path and not self.target_resolved():
            if not (flying_to_box and cands):
                return                    # keep going (a box target yields to new frontiers)
        if self.target and self.target_resolved():
            self.stats['goals'] += 1
        self.target, self.target_box = None, None

        if cands:
            self.empty_checks = 0
            for _, cell, w in sorted(cands)[:5]:
                pts = self.plan(cell, 'frontier')
                if pts:
                    self.target, self.target_kind = (cell, w), 'frontier'
                    self.last_frontiers['chosen'] = [round(w[0], 2), round(w[1], 2)]
                    self.set_path(pts)
                    known, total = self.explored_boxes()
                    self.event(f'Frontier -> ({w[0]:.2f}, {w[1]:.2f}) A* {self.last_plan["flown_m"]:.1f} m '
                               f'| {len(cands)} frontiers | {known}/{total} boxes')
                    return
                self.blacklist.append(w)
                self.stats['skipped'] += 1
                self.event(f'Frontier ({w[0]:.2f}, {w[1]:.2f}) unreachable: {self.fail_reason}', warn=True)
            return

        # no visible frontier inside the arena
        known, total = self.explored_boxes()
        if known >= self.complete_ratio * total and self.now() - self.t_start >= self.min_explore:
            self.empty_checks += 1
            if self.empty_checks >= self.done_checks:
                self.clear_path()
                self.set_state('RETURN_HOME', f'exploration complete ({known}/{total} grid boxes mapped)')
            return
        if self.approach_unknown_box():
            self.empty_checks = 0
            return
        self.empty_checks += 1
        if self.empty_checks >= self.done_checks and self.now() - self.t_start >= self.min_explore:
            g = self.arena_boxes()
            missing = [layers.grid_box_name(i, j) for j in range(g.shape[0])
                       for i in range(g.shape[1]) if g[j, i] == -1]
            self.clear_path()
            self.set_state('RETURN_HOME', f'no reachable unmapped area left ({known}/{total} boxes mapped; '
                                          f'unmapped: {", ".join(missing[:15])}'
                                          f'{" ..." if len(missing) > 15 else ""}; '
                                          f'last planning failure: {self.fail_reason or "none"})')

    def frontier_candidates(self):
        """Frontier clusters from explore_algo, inside the arena, as reachable goal cells."""
        x0, y0, x1, y1 = self.bounds
        inside = np.zeros(self.mp.free_mask.shape, dtype=bool)
        c0 = max(0, int(math.floor((x0 - self.mp.origin_x) / self.mp.resolution)))
        c1 = min(self.mp.width, int(math.ceil((x1 - self.mp.origin_x) / self.mp.resolution)))
        r0 = max(0, int(math.floor((y0 - self.mp.origin_y) / self.mp.resolution)))
        r1 = min(self.mp.height, int(math.ceil((y1 - self.mp.origin_y) / self.mp.resolution)))
        inside[r0:r1, c0:c1] = True
        inflated = (self.cost >= layers.INSCRIBED) & (self.cost != layers.UNKNOWN)
        try:
            _, clusters = self.find_frontiers(self.mp.free_mask & inside, self.mp.unknown_mask & inside, inflated)
        except Exception:  # noqa: BLE001
            self.algo_error(f"explore_algo ({self.algos['explore']})")
            clusters = []
        clusters = [c for c in clusters if len(c.get('cells', ())) >= self.min_size]
        here = self.mp.world_to_grid(*self.pose[:2])
        if self.select_frontier is not None and clusters and here is not None:
            try:                                   # the algorithm chooses the cluster itself
                k = self.select_frontier(clusters, here)
                if k is not None and 0 <= int(k) < len(clusters):
                    clusters = [clusters[int(k)]] + [c for i, c in enumerate(clusters) if i != int(k)]
            except Exception:  # noqa: BLE001
                self.algo_error('select_frontier')
        cands, skipped = [], 0
        for rank, g in enumerate(clusters):
            cells = [(int(c[0]), int(c[1])) for c in g['cells']]
            cell = ex.frontier_target(cells, self.blocked_min, int(0.5 / self.mp.resolution))
            if cell is None:
                continue
            w = self.mp.grid_to_world(*cell)
            if any(math.dist(w, b) < 0.4 for b in self.blacklist):
                skipped += 1
                continue
            d = math.dist(w, self.pose[:2])
            # with select_frontier the algorithm's order wins, otherwise nearest first
            cands.append((rank if self.select_frontier is not None else d, cell, w))
        self.last_frontiers = {'clusters': len(clusters), 'candidates': len(cands),
                               'blacklisted': skipped,
                               'nearest_m': round(min(math.dist(c[2], self.pose[:2]) for c in cands), 2)
                               if cands else None}
        return cands

    def box_skipped(self, box):
        """True while a box is blacklisted: for box_retry_time after a failure, for good
        after box_max_failures failures."""
        n, t = self.box_blacklist.get(box, (0, -1e9))
        return n >= self.box_max_fail or self.now() - t < self.box_retry

    def box_failed(self, box):
        n, _ = self.box_blacklist.get(box, (0, 0.0))
        self.box_blacklist[box] = (n + 1, self.now())

    def approach_unknown_box(self):
        """Fly toward the nearest unmapped grid box, planning through unknown space."""
        g = self.arena_boxes()
        cs = (self.bounds[2] - self.bounds[0]) / g.shape[1]
        boxes = []
        for j in range(g.shape[0]):
            for i in range(g.shape[1]):
                if g[j, i] == -1 and not self.box_skipped((i, j)):
                    c = (self.bounds[0] + (i + 0.5) * cs, self.bounds[1] + (j + 0.5) * cs)
                    boxes.append((math.dist(c, self.pose[:2]), (i, j), c))
        if not boxes:
            return False
        loose = ex.obstacle_mask(self.cost, layers.INSCRIBED, block_unknown=False)
        for _, box, c in sorted(boxes)[:5]:
            gc = self.mp.world_to_grid(*c)
            cell = ex.nearest_free(loose, gc, int(0.5 / self.mp.resolution)) if gc else None
            pts = self.plan(cell, f'box {layers.grid_box_name(*box)}', unknown_ok=True)
            if pts:
                self.target, self.target_kind = (cell, self.mp.grid_to_world(*cell)), 'box'
                self.target_box = box
                self.set_path(pts)
                known, total = self.explored_boxes()
                self.event(f'No frontier visible: heading for unmapped box {layers.grid_box_name(*box)} '
                           f'({self.last_plan["flown_m"]:.1f} m) | {known}/{total} boxes')
                return True
            self.get_logger().warn(f'Cannot plan to box {layers.grid_box_name(*box)}: {self.fail_reason}',
                                   throttle_duration_sec=2.0)
            self.box_failed(box)
        return False

    def return_step(self):
        if self.path:
            return
        if math.dist(self.pose[:2], self.home) < self.home_tol:
            self.clear_path()
            if self.land:
                self.pub_alt.publish(Float64(data=0.0))
                self.set_state('LANDING', 'at home, landing')
            else:
                self.set_state('DONE', 'at home, hovering')
            return
        hc = self.mp.world_to_grid(*self.home)
        home_cell = ex.nearest_free(self.blocked_min, hc, 10) if hc else None
        pts = self.plan(home_cell, 'home')
        if not pts:                                   # fall back: allow unmapped cells
            pts = self.plan(home_cell, 'home', unknown_ok=True)
        if not pts:
            self.get_logger().warn(f'No path home yet ({self.fail_reason}), retrying',
                                   throttle_duration_sec=2.0)
            return
        pts[-1] = self.home
        self.target, self.target_kind, self.target_box = (home_cell, self.home), 'home', None
        self.set_path(pts)
        self.event(f'Returning home: A* shortest path {self.last_plan["flown_m"]:.1f} m')

    # ================================================================ path following
    def follow(self):
        if self.state not in ('EXPLORE', 'RETURN_HOME') or not self.path:
            return
        if not self.update_pose():
            return
        x, y, yaw = self.pose
        goal = self.path[-1]
        tol = self.home_tol if self.state == 'RETURN_HOME' else self.goal_tol
        if math.dist((x, y), goal) < tol:
            self.clear_path()
            if self.state == 'EXPLORE' and self.target and not self.target_resolved():
                if self.target_box is not None:
                    self.box_failed(self.target_box)          # reached, box still unmapped
                else:
                    self.blacklist.append(self.target[1])     # seen from here and still unknown
                self.stats['skipped'] += 1
            return
        window = self.path[self.progress:self.progress + 40]
        k = min(range(len(window)), key=lambda i: math.dist((x, y), window[i]))
        self.progress += k
        target = goal
        for q in self.path[self.progress:]:
            if math.dist((x, y), q) >= self.lookahead:
                target = q
                break
        dx, dy = target[0] - x, target[1] - y
        d = math.hypot(dx, dy)
        v = min(self.speed, 1.2 * math.dist((x, y), goal))
        # slow down before turns: compare the direction now with the path ~0.8 m ahead
        far = goal
        for q in self.path[self.progress:]:
            if math.dist((x, y), q) >= 0.8:
                far = q
                break
        if d > 1e-6 and math.dist((x, y), far) > 1e-6:
            a1 = math.atan2(dy, dx)
            a2 = math.atan2(far[1] - y, far[0] - x)
            turn = abs(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1)))
            v *= max(0.35, math.cos(min(turn, math.pi / 2)))
        vxw, vyw = (v * dx / d, v * dy / d) if d > 1e-6 else (0.0, 0.0)
        cmd = Twist()
        cmd.linear.x = math.cos(yaw) * vxw + math.sin(yaw) * vyw      # map -> body frame
        cmd.linear.y = -math.sin(yaw) * vxw + math.cos(yaw) * vyw
        if self.face_travel and d > 0.15:
            h = math.atan2(dy, dx)
            err = math.atan2(math.sin(h - yaw), math.cos(h - yaw))
            cmd.angular.z = max(-1.0, min(1.0, 1.5 * err))
        self.pub_cmd.publish(cmd)

    # ================================================================ outputs
    def publish_status(self):
        """JSON snapshot of what the planner is doing, for mission_monitor.py."""
        if self.cost is None:
            return
        g = self.arena_boxes()
        rows = []
        for j in range(g.shape[0] - 1, -1, -1):
            rows.append(''.join('#' if v == 100 else ('.' if v == 0 else '?') for v in g[j]))
        known, total = int((g != -1).sum()), g.size
        st = {
            'state': self.state,
            't': round(self.now() - self.t_start, 1) if self.t_start is not None else 0.0,
            'pose': [round(v, 2) for v in self.pose] if self.pose else None,
            'pose_source': self.where.source,
            'home': [round(v, 2) for v in self.home] if self.home else None,
            'airborne': self.airborne,
            'fence': self.fence_state,
            'boxes': {'mapped': known, 'total': total, 'occupied': int((g == 100).sum())},
            'grid_rows': rows,
            'bounds': list(self.bounds),
            'target': {'kind': self.target_kind if self.target else None,
                       'xy': [round(v, 2) for v in self.target[1]] if self.target else None,
                       'box': layers.grid_box_name(*self.target_box) if self.target_box else None},
            'path_left_m': round(self.path_left(), 2),
            'frontiers': self.last_frontiers,
            'astar': {k: (list(v) if isinstance(v, tuple) else v) for k, v in self.last_plan.items()},
            'stats': {k: (round(v, 1) if isinstance(v, float) else v) for k, v in self.stats.items()},
            'events': list(self.events),
            'algorithms': self.algos,
        }
        self.pub_status.publish(String(data=json.dumps(st)))

    def publish_markers(self):
        if self.cost is None:
            return
        frame = self.mp.frame_id or 'map'
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        pts = Marker()
        pts.header.frame_id, pts.header.stamp = frame, stamp
        pts.ns, pts.id, pts.type, pts.action = 'frontier_cells', 0, Marker.POINTS, Marker.ADD
        pts.scale.x = pts.scale.y = 0.06
        pts.color.r, pts.color.g, pts.color.b, pts.color.a = 0.2, 0.6, 1.0, 0.9
        pts.pose.orientation.w = 1.0
        if self.state == 'EXPLORE':
            ys, xs = np.nonzero(ex.frontier_cells(self.mp, self.bounds))
            for gx, gy in list(zip(xs.tolist(), ys.tolist()))[::3]:
                wx, wy = self.mp.grid_to_world(gx, gy)
                pts.points.append(Point(x=wx, y=wy, z=0.05))
        arr.markers.append(pts)

        def sphere(ns, i, xy, rgb, size):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type = ns, i, Marker.SPHERE
            m.action = Marker.ADD if xy is not None else Marker.DELETE
            if xy is not None:
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), 0.3
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = size
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 0.9
            return m

        arr.markers.append(sphere('target', 1, self.target[1] if self.target else None, (1.0, 0.85, 0.0), 0.3))
        arr.markers.append(sphere('home', 2, self.home, (0.1, 0.9, 0.2), 0.35))
        for i, b in enumerate(self.blacklist[-50:]):
            arr.markers.append(sphere('skipped', 10 + i, b, (0.9, 0.2, 0.2), 0.12))
        self.pub_front.publish(arr)


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub_cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
