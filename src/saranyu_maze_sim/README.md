# saranyu_maze_sim

> This is the copy inside `~/Documents/saranyu_drone_sim`. Run it with the `simdrone` command; see `~/Documents/saranyu_drone_sim/README.md`. Its algorithms folder is `~/Documents/saranyu_drone_sim/algorithms`. The build commands below refer to the development copy in `~/ros2_ws`.

Gazebo Harmonic + ROS 2 Jazzy simulation of the Saranyu V7 drone (Team Saranyu, NIDAR 2026 AirMouse). The drone takes off from the launch area, explores the whole 15 x 15 m maze on its own using **frontier exploration + the team A\***, builds a live 2D SLAM map in RViz, then flies the shortest path home and lands.

Everything is in this one folder (`~/ros2_ws/src/saranyu_maze_sim`): the drone model, worlds, maps, nodes and RViz layouts. The path-planning algorithms themselves are **your own files in `~/Documents/saranyu_drone_sim/algorithms/`** (section 3), loaded when the simulation starts.

![Default arena](docs/arena_15x15_layout.png)

## 1. Build (once, and after every change)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-slam-toolbox \
                 ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-rviz2 ros-jazzy-tf2-ros-py
cd ~/ros2_ws
colcon build --packages-select saranyu_maze_sim
source install/setup.bash
```

## 2. Run the autonomous mission

**Terminal 1: simulation + mission**
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch saranyu_maze_sim maze_sim.launch.py autostart:=true
```
Gazebo and RViz open together. The drone takes off to 1 m and the mission starts by itself. The first lines of the explorer's output name the algorithm files in use.

**Terminal 2: watch the planner think**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run saranyu_maze_sim mission_monitor.py
```
Refreshes twice a second: what frontier exploration sees and chooses, what the team A* planned (cells, metres, clearance, time, or why it failed), progress counters, a 15 x 15 picture of the arena with the drone (D), its goal (T) and home (H), and the last events.

Without `autostart:=true` the drone hovers after take-off until you start it:
```bash
ros2 topic pub --once /saranyu/mission_start std_msgs/msg/Empty "{}"
```

| Command | Effect |
|---|---|
| `ros2 topic pub --once /saranyu/return_home std_msgs/msg/Empty "{}"` | Stop exploring, fly home now |
| `ros2 topic pub --once /saranyu/mission_abort std_msgs/msg/Empty "{}"` | Stop and hover in place |
| `ros2 topic echo /saranyu/mission_state` | IDLE, EXPLORE, RETURN_HOME, LANDING, DONE, ABORTED |

## 3. Your algorithms folder: `~/Documents/saranyu_drone_sim/algorithms/`

The mission runs whatever is in this folder. Defaults: `frontier_explorer.py` (exploration), `astar.py` (path planning to each frontier and back home), `map_processor.py` (reads `/map`). To test another algorithm, copy its `.py` file into the folder and name it at launch (file name without `.py`):

```bash
ros2 launch saranyu_maze_sim maze_sim.launch.py autostart:=true path_algo:=my_dstar
ros2 launch saranyu_maze_sim maze_sim.launch.py autostart:=true explore_algo:=my_frontier
```
Nothing to build: the files are read at start-up. What a file must contain:

| Type | Needs (in a class, or as plain functions) | Returns |
|---|---|---|
| Exploration (`explore_algo`) | `find_frontiers(free_mask, unknown_mask, inflated_mask=None)` | `(frontier_mask, clusters)`; each cluster a dict with `"cells": [(x, y), ...]` |
| Path planning (`path_algo`) | `plan(obstacle_mask, start, goal)` | list of `(x, y)` grid cells from start to goal, or `None` |
| Map (`map_algo`) | class with `update(msg)`, `free_mask`, `occupied_mask`, `unknown_mask`, `world_to_grid`, `grid_to_world` | |

Masks are 2D numpy bool arrays indexed `[y, x]`; `obstacle_mask` is True where the drone may not go. An exploration class may also define `select_frontier(clusters, robot_cell)` returning the index of the cluster to visit; without it the nearest reachable cluster is visited. If `__init__` takes `min_cluster_size` it gets 8 (cells). If a file is missing, the package's own copy is used and the log says so; if an algorithm raises an error, the traceback is logged and the mission carries on.

## 4. How the two algorithms work together

```
LiDAR (/scan) -> SLAM Toolbox -> /map -> MapProcessor (team) -> cost map -> obstacle mask
                                                                     |
          frontier exploration: WHERE next?  <------------------------+
          (edge between mapped free space and unmapped space)        |
                         |                                           |
                         v                                           v
          team A* (AStarPlanner.plan, unchanged): HOW to get there, shortest safe path
                         |
                         v
          straight-line shortcuts -> pure pursuit -> /cmd_vel -> flight_interface (fence) -> drone
```

1. **Home** = where the mission starts (the launch area, outside the entry).
2. **Explore:** find frontiers inside the arena, take the nearest reachable one, plan to it with the team A*, fly. As soon as that frontier has been seen, choose the next one. A frontier that is still unresolved after a visit is skipped. At the launch pad (nothing inside the arena mapped yet) it flies toward the nearest unmapped grid box, which takes it through the entry.
3. **Complete** when all **225** grid boxes are mapped, then the team A* plans the **shortest path home** and the drone **lands**.

A* input: a True/False grid. Blocked = walls, the drone radius (0.30 m), cells closer than about 0.36 m to a wall, and every unmapped cell (the drone only flies through space it has seen). If a doorway is drawn slightly narrow in the map, A* retries with only the drone radius blocked. Paths are then straightened with line-of-sight shortcuts that keep the same clearance.

Safety nets: the virtual fence in `flight_interface` caps speed toward any obstacle closer than 0.80 m (zero at 0.40 m); a goal is dropped if the fence holds the drone for 4 s or the remaining path does not shrink for 12 s; newly mapped walls across the path trigger a replan.

Offline test of this exact code (true arena geometry, simulated 6 m LiDAR, SLAM-like map, the real fence, a drone with 0.3 s lag and 1 m/s^2 acceleration): default arena 225/225 boxes, 13.6 min, landed 0.10 m from home, never closer than 0.38 m to a wall; generated arenas seed 3 and 11: 225/225, 21.7 and 14.2 min.

## 5. What RViz shows (Fixed Frame: map)

| Display | Topic | Meaning |
|---|---|---|
| SLAM map | `/map` | Live 2D map built by SLAM Toolbox |
| Cost map (around drone) | `/saranyu/local_costmap` | 4 x 4 m window centred on the drone: walls (magenta), props-touch zone (cyan), fence band (red to blue) |
| Arena grid boxes / labels | `/saranyu/arena_grid`, `/saranyu/arena_labels` | 1 m boxes A1..O15: grey unknown, green free, red = something inside the box |
| Exploration | `/saranyu/frontiers` | Frontier cells (blue), current goal (yellow), skipped (red), home (green) |
| Planned path (raw) | `/saranyu/path_raw` | The team A* path, cell by cell (grey) |
| Path being flown | `/saranyu/path` | After shortcuts (green) |
| Virtual fence | `/saranyu/fence_markers` | Drone disc and 0.80 m fence ring: green / orange (slowing) / red (stopped) |
| LaserScan | `/scan` | Filtered LiDAR returns |

## 6. If RViz and Gazebo disagree

* **Leftover Gazebo from an earlier run (`kill_stale:=true`, default).** Ctrl+C does not always end Gazebo. A leftover simulation keeps publishing its own drone, clock and LiDAR into ROS, so RViz, SLAM and the mission receive two drones' data mixed together (positions and time jump; the log shows `TF_OLD_DATA`). The launch file now stops any leftover Gazebo before it starts. By hand: `pkill -f "gz sim"`.

* **SLAM drift (`scan_matching:=false`, default).** Odometry in the simulation is Gazebo's exact pose. SLAM Toolbox's scan matching can only add error, and in a maze of long, identical 1 m corridors it slid the map by metres (the map frame moved away from the world). Now the map is built from the exact odometry and lines up with Gazebo. `scan_matching:=true` turns scan matching and loop closing back on, as on the real drone, whose odometry (RF2O) drifts.
* **Floor hits (`floor_filter:=true`, default).** The 2D LiDAR tilts with the drone. At 11 deg of tilt, beams 1.1 m above the floor reach it about 5.5 m away, inside the 6 m range, and look exactly like walls. `scan_filter.py` removes every beam whose return lies where that beam meets the floor, given the drone's roll, pitch and height. The velocity controller is also limited to 1 m/s^2, which keeps the tilt to about 6 deg.
* All nodes take the drone pose from TF `map -> base_link`, so the planner and the RViz layers stay correct even when SLAM does shift the map.
* Gazebo's server and window run as one process started by `ros_gz_sim`, so the window always shows the simulation that ROS is connected to.

Check: `ros2 run tf2_ros tf2_echo map odom` should print a translation of 0 0 0 with the defaults.

## 7. Files

| File | Role |
|---|---|
| `launch/maze_sim.launch.py` | Starts everything (section 9 lists the arguments) |
| `scripts/explorer.py` | Mission: frontier exploration + team A*, return home, landing |
| `scripts/mission_monitor.py` | Terminal view of the planner (terminal 2) |
| `scripts/team_astar.py`, `scripts/map_processor.py` | Package copies of the team A* and MapProcessor, used only if the folder lacks them |
| `scripts/saranyu_explore.py` | Frontier cells and clusters, obstacle mask, shortcuts |
| `scripts/saranyu_layers.py` | Cost map and 15 x 15 arena grid |
| `scripts/saranyu_pose.py` | Drone pose in the map frame (TF) |
| `scripts/algo_loader.py` | Loads your algorithm files from the folder |
| `scripts/flight_interface.py` | Take-off, altitude hold, virtual fence, `/cmd_vel` -> Gazebo |
| `scripts/scan_filter.py` | `/scan_raw` -> `/scan`: frame `laser`, floor hits removed |
| `scripts/map_layers.py` | Cost maps and arena grid for RViz |
| `urdf/saranyu_v7_gazebo.urdf` | Airframe (copy of `saranyu_v7_description`) |
| `urdf/saranyu_v7_sim.urdf.xacro` | Adds LiDAR, IMU, motors, velocity controller, odometry |
| `config/slam_toolbox_sim.yaml`, `config/bridge.yaml` | SLAM and ROS-Gazebo bridge settings |
| `worlds/`, `maps/`, `rviz/` | Arenas, ground-truth maps, RViz layouts |
| `scripts/wasd_teleop.py`, `planner_harness.py`, `map_processor_node.py`, `generate_arena.py`, `waypoint_demo.py` | Tools (section 8) |

## 8. Tools

**Fly by keyboard** (not during a mission): `ros2 run saranyu_maze_sim wasd_teleop.py`. W/S forward/back, A/D sideways, Q/E turn, R/F up/down, Space hover, T/G take off/land, +/- speed. Launch with `explorer:=false` to fly alone.

**New arenas** (the real layout is secret, so test many):
```bash
ros2 run saranyu_maze_sim generate_arena.py --seed 3 --out ~/saranyu_arenas
ros2 launch saranyu_maze_sim maze_sim.launch.py world:=$HOME/saranyu_arenas/arena_seed3.sdf autostart:=true
```

**Single-goal planner test** (separate tool with its own folder `~/saranyu_algorithms` and `def plan(problem)` contract; the mission itself uses section 3):
```bash
ros2 launch saranyu_maze_sim maze_sim.launch.py explorer:=false
ros2 run saranyu_maze_sim planner_harness.py --ros-args -p algorithm:=team_astar_goal
```
Click "2D Goal Pose" in RViz. Results go to `~/saranyu_algorithms/results.csv`.

**Save the map:**
```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/saranyu_arena --fmt png \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

**Nav2** on a saved map: `ros2 launch saranyu_maze_sim maze_sim.launch.py map_source:=nav2 rviz:=false`, then `ros2 launch saranyu_maze_sim navigation2.launch.py use_sim_time:=True map:=$HOME/maps/saranyu_arena.yaml`.

## 9. Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `autostart` | `false` | Start the mission by itself once airborne |
| `algo_dir` | `~/Documents/saranyu_drone_sim/algorithms` | Folder with your algorithm files |
| `explore_algo`, `path_algo`, `map_algo` | `frontier_explorer`, `astar`, `map_processor` | Files in `algo_dir` (without `.py`) |
| `kill_stale` | `true` | Stop Gazebo left running by an earlier launch |
| `world` | `arena` | `arena`, `maze` or a generated `.sdf` path |
| `map_source` | `slam` | `slam`, `gt` (ground truth), `none`, `nav2` |
| `scan_matching` | `false` | SLAM Toolbox scan matching + loop closing |
| `floor_filter` | `true` | Remove LiDAR floor hits when the drone tilts |
| `explorer` | `true` | Start the explorer node |
| `x`, `y`, `yaw` | world launch point | Spawn pose |
| `target_altitude` | `1.0` | Hold altitude (m) |
| `robot_radius`, `fence_distance`, `fence` | `0.30`, `0.5`, `true` | Drone size and virtual fence |
| `max_speed`, `cmd_timeout` | `1.0`, `0.75` | Speed limit (m/s), hover if `/cmd_vel` silent (s) |
| `lidar_range`, `lidar_z` | `6.0`, `0.10` | LiDAR range and height above `base_link` (m) |
| `gui`, `rviz` | `true` | Set `false` for headless runs |

## 10. Topics

| Topic | Type | Notes |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | SLAM map, 0.05 m cells, frame `map` |
| `/odom` | `nav_msgs/Odometry` | Gazebo ground truth, frame `odom` |
| `/scan_raw`, `/scan` | `sensor_msgs/LaserScan` | Raw from Gazebo; filtered, frame `laser` |
| `/cmd_vel` | `geometry_msgs/Twist` | Body frame; `linear.z = 0` keeps altitude hold |
| `/saranyu/mission_state` | `std_msgs/String` | Explorer state |
| `/saranyu/mission_status` | `std_msgs/String` | JSON snapshot for `mission_monitor.py` |
| `/saranyu/path_raw`, `/saranyu/path` | `nav_msgs/Path` | A* cells; path flown |
| `/saranyu/fence_state` | `std_msgs/String` | `clear`, `slowing`, `stop` |

## 11. Known limitations

1. **Tight corridors.** 1 m corridors (0.95 m between panels) and a 426 mm drone leave a few centimetres at doorway corners; the fence slows the drone there.
2. **Odometry is ground truth.** On the real drone RF2O provides odometry and SLAM must use scan matching.
3. **Velocity-controlled flight model**, not ArduPilot SITL; controller gains are estimates; mass excludes the battery.
4. **Survivors are simple shapes**; swap in a realistic model for camera/YOLO tests.
5. **Gazebo's "Visualize lidar" panel** may draw the rays from the arena corner (world origin) instead of the drone; the data itself is correct, as RViz's LaserScan display shows.
