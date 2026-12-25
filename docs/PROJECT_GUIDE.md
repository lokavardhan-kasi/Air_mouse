# Saranyu Drone Simulation: project guide

> Setup on a new computer, pushing to GitHub and troubleshooting are in the [main README](../README.md). This guide explains how the simulation works, the problems we solved and the results.

**Autonomous indoor exploration drone in Gazebo, for the NIDAR 2026 AirMouse challenge**
Team Saranyu, MVGR College of Engineering

In this simulation a virtual copy of our drone, *Saranyu V7*, takes off outside a 15 m x 15 m maze and enters it on its own. It explores every part of the maze while drawing a map with its laser scanner, then flies the shortest route back to where it started and lands. Nobody steers it. One command starts everything:

```bash
simdrone
```

<p align="center">
  <img src="images/r1_slam_map_first_run.png" width="520" alt="Map of the maze drawn by the drone during the first successful run">
  <br><em>The map the drone drew by itself during the first successful run (13 December 2026). Black lines are walls; the grey wedge at the bottom is the open floor outside the entrance.</em>
</p>

---

## Contents

1. [Quick start](#1-quick-start)
2. [The basics, explained simply](#2-the-basics-explained-simply)
3. [What the simulation does](#3-what-the-simulation-does)
4. [The commands and what each one does](#4-the-commands-and-what-each-one-does)
5. [Problems we faced and how we solved them](#5-problems-we-faced-and-how-we-solved-them)
6. [Results](#6-results)
7. [Folder structure](#7-folder-structure)
8. [Known limitations and next steps](#8-known-limitations-and-next-steps)

---

## 1. Quick start

**You need:** a computer with **Ubuntu 24.04**, **ROS 2 Jazzy** and **Gazebo Harmonic**. (Section 2 explains what these are.) If ROS 2 Jazzy is not installed yet, follow the official guide at <https://docs.ros.org/en/jazzy/Installation.html> (the "desktop" install), then install the extra packages:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-nav2-map-server \
  ros-jazzy-tf2-ros-py python3-colcon-common-extensions python3-numpy
```

**Get the folder** (either way works, and the folder can live anywhere):

```bash
git clone https://github.com/Monish1902/saranyu_drone_sim.git ~/Documents/saranyu_drone_sim     # from GitHub
# or: unzip saranyu_drone_sim.zip -d ~/Documents                    # from the zip file
```

**One-time setup** (adds the `simdrone` command, checks the packages above and builds the simulation, about half a minute):

```bash
cd ~/Documents/saranyu_drone_sim
bash install_simdrone.sh && source ~/.bashrc
```

**Run it:**

```bash
simdrone
```

Three windows open: **Gazebo** (the virtual world), **RViz** (what the drone knows) and the **mission monitor** (what the planner is thinking). The drone takes off and the mission starts by itself. Press **Ctrl+C** in the terminal where you typed `simdrone` to stop everything.

---

## 2. The basics, explained simply

This section is for readers who have never used a robot simulator. It explains each tool once, in plain words.

### 2.1 What is a simulation?

A simulation is a video game version of the real world that follows the laws of physics. Instead of flying the real drone (and risking a crash), we fly a virtual drone with the same size, weight and sensors inside a virtual maze. If the software works here, it is far more likely to work on the real drone.

### 2.2 ROS 2: how the programs talk to each other

**ROS 2** (Robot Operating System 2) is not an operating system like Windows; it is a toolkit that lets many small programs work together as one robot.

* Each small program is called a **node**. One node reads the laser scanner, another draws the map, another decides where to fly.
* Nodes talk by publishing **messages** on named channels called **topics**, much like posting letters to named mailboxes. For example, the laser scanner node posts each scan to the mailbox `/scan`, and any node that needs scans reads from `/scan`.
* Because the nodes only share mailboxes, any node can be swapped for another one (for example a different path-planning algorithm) without touching the rest.

We use the ROS 2 version called **Jazzy**.

### 2.3 Gazebo: the virtual world

**Gazebo** (version **Harmonic**) is the simulator. It holds the virtual world (floor, maze walls, survivors), the virtual drone, and the physics: gravity, motor thrust, collisions. It also imitates the drone's sensors, such as the laser scanner, and produces the same kind of data a real sensor would.

Gazebo has two parts: the **server**, which does the physics calculations, and the **window**, which only shows a 3D picture of the world. In this project both run together.

### 2.4 RViz: what the drone knows

**RViz** is a viewer for ROS 2 data. It shows the world *as the drone understands it*: the map it has drawn so far, its own position on that map, the laser points and its planned path.

> **Gazebo shows the truth. RViz shows the drone's belief.** When the two disagree, something in between is wrong. Most of the problems in Section 5 were found exactly this way.

### 2.5 The LiDAR (laser scanner)

The drone carries an **RPLIDAR A1** laser scanner. It spins and measures the distance to the nearest obstacle in 360 directions, once per degree, up to 6 m away, eight times a second. The result, called a **scan**, is a ring of dots marking where the walls are. It only sees in one flat horizontal plane at the height of the scanner.

### 2.6 SLAM and the occupancy-grid map

**SLAM** (Simultaneous Localisation And Mapping) means building a map while working out where you are on it. We use the **SLAM Toolbox** package. It combines the scans into an **occupancy grid**: the floor is divided into small squares of 5 cm x 5 cm (**cells**), and every cell is one of:

| Cell | Meaning | Colour in the map |
|---|---|---|
| Free | The laser has passed through it: nothing there | White |
| Occupied | A laser beam stopped there: a wall or object | Black |
| Unknown | Not seen yet | Grey |

### 2.7 Frontier exploration: deciding **where** to go

A **frontier** is the border between the known, free part of the map and the unknown part, the "edge of the explored area". Flying to a frontier always reveals new space. The drone repeatedly picks the nearest reachable frontier, flies there, looks around, and repeats, until there is no unknown space left.

### 2.8 A* (A-star): deciding **how** to get there

**A\*** is a classic algorithm for the shortest route on a grid. Given the map, the drone's cell and the goal cell, it searches outwards, always trying first the cells that look closest to the goal, and returns the shortest chain of cells that avoids walls. We use it to reach every frontier and, at the end, to fly the shortest path home.

### 2.9 Coordinate frames (where is "here"?)

Positions are always measured from some reference point, called a **frame**:

* `map`: the map's corner (fixed in the world),
* `odom`: where the drone's position estimate started,
* `base_link`: the drone's body centre,
* `laser`: the laser scanner, 10 cm above the body centre.

ROS 2 keeps track of how these frames sit relative to each other (a system called **TF**), so that a laser dot measured from the drone can be placed correctly on the map. Mixing up two frames was one of our hardest bugs (Section 5, problem 3).

### 2.10 How everything fits together

```mermaid
flowchart LR
    subgraph GZ["Gazebo: the virtual world"]
        W["Maze world"] --- D["Drone model<br/>motors, LiDAR, IMU"]
    end
    D -- "laser scan, position" --> B["ros_gz_bridge<br/>(Gazebo to ROS 2)"]
    B -- "/scan_raw" --> F["scan_filter<br/>removes floor hits"]
    F -- "/scan" --> S["SLAM Toolbox<br/>draws the map"]
    S -- "/map" --> E["explorer<br/>frontier + A*"]
    S -- "/map" --> L["map_layers<br/>safety margins, grid"]
    F -- "/scan" --> FI["flight_interface<br/>take-off, altitude, fence"]
    E -- "/cmd_vel (fly this way)" --> FI
    FI -- "velocity command" --> B
    B -- "velocity command" --> D
    E -- "/saranyu/mission_status" --> M["mission_monitor<br/>(terminal)"]
    S --> R["RViz"]
    L --> R
    E --> R
```

In words: Gazebo produces laser scans and the drone's position; the **bridge** hands them to ROS 2; the **scan filter** cleans the scans; **SLAM Toolbox** turns them into the map; the **explorer** chooses where to go (frontier) and how (A\*) and sends "fly this way" commands; the **flight interface** applies safety limits and passes the commands back through the bridge to the motors in Gazebo. RViz and the mission monitor only watch.

---

## 3. What the simulation does

### 3.1 The arena

The world `arena_15x15.sdf` follows the NIDAR AirMouse rules:

* a **15 m x 15 m** maze with 2.44 m (8 ft) high walls and a roof, built on a **1 m grid**: 15 x 15 = **225 grid boxes**, named **A1 to O15** (columns A to O from west to east, rows 1 to 15 from south to north);
* corridors 1 m wide; **six 2 m x 2 m rooms**, each with one **survivor** (a simple human figure) and some debris;
* **one entrance**, in box **H1** on the south wall, and a 2 ft x 2 ft **launch pad** (yellow) just outside it, where the drone starts.

<p align="center"><img src="../src/saranyu_maze_sim/docs/arena_15x15_layout.png" width="420" alt="Layout of the arena"></p>

### 3.2 The mission, step by step

1. **Take-off.** The drone lifts off the pad to 1.0 m and holds that height.
2. **Home.** The take-off position is remembered as *home*.
3. **Enter the maze.** At first only the entrance is visible, so the drone flies towards the nearest unmapped grid box, which takes it through the entrance.
4. **Explore.** Repeatedly: find the frontiers, choose the nearest one it can reach, plan the route with A\*, fly it. As soon as that frontier has been seen, choose the next one. The map grows in RViz in real time.
5. **Finish exploring** when all 225 grid boxes are mapped.
6. **Return home** along the shortest A\* path through the now-known maze.
7. **Land** on the pad.

In our tests the whole mission took 12 to 22 minutes of simulated time, depending on the maze, within the 30-minute limit of the challenge.

### 3.3 The parts (functions) of the simulation

| # | Part | File | What it does |
|---|---|---|---|
| 1 | Maze world | `worlds/arena_15x15.sdf` | The walls, rooms, survivors, roof and launch pad |
| 2 | Drone model | `urdf/saranyu_v7_gazebo.urdf`, `urdf/saranyu_v7_sim.urdf.xacro` | Frame 426 mm x 426 mm, 4.88 kg; four motors, a velocity controller, the LiDAR (360 beams, 0.15 to 6 m, 8 per second), an IMU and a position sensor |
| 3 | Bridge | `config/bridge.yaml` | Passes data between Gazebo and ROS 2 (scan, position, clock, motor commands) |
| 4 | Scan filter | `scripts/scan_filter.py` | Removes laser beams that hit the floor when the drone tilts (problem 3) and labels each scan with the `laser` frame |
| 5 | SLAM | `config/slam_toolbox_sim.yaml` | SLAM Toolbox builds the map `/map` from the scans, updated every second |
| 6 | Flight interface | `scripts/flight_interface.py` | Take-off, altitude hold, speed limit (1.0 m/s), hover if commands stop for 0.75 s, and the **virtual fence** (below) |
| 7 | Map layers | `scripts/map_layers.py` | Builds the safety-margin map (cost map), the 4 m x 4 m window around the drone and the 225-box grid with labels, for RViz |
| 8 | Explorer | `scripts/explorer.py` | The mission brain: frontier exploration + A*, return home, landing (below) |
| 9 | Algorithm loader | `scripts/algo_loader.py` | Loads the exploration, path-planning and map-reading algorithms from the `algorithms/` folder |
| 10 | Mission monitor | `scripts/mission_monitor.py` | Live text view of what the planner is doing (Section 4.4) |
| 11 | RViz layout | `rviz/maze_sim.rviz` | The RViz screen: map, grid, labels, fence ring, frontiers, paths, laser points |
| 12 | Launch file | `launch/maze_sim.launch.py` | Starts parts 1 to 11 in the right order with the right settings |

**The virtual fence** (flight interface). The drone's radius including propellers is 0.30 m. For any obstacle the laser sees within **0.80 m**, the part of the drone's speed pointing *towards* that obstacle is reduced, down to zero at **0.40 m**. Moving along a wall or away from it is never blocked, so the drone slides along walls instead of hitting them. RViz shows the fence as a ring: green (clear), orange (slowing), red (stopped).

**The explorer in detail.**

* *Safety margins.* Before A\* runs, the map is turned into a yes/no grid of blocked cells: walls, the drone's radius around them, and cells closer than about 0.36 m to a wall. Unknown cells are blocked too, so the drone only flies through space it has seen. If a doorway looks slightly too narrow on the map, A\* tries again keeping only the drone's own 0.30 m radius clear.
* *Smoothing.* A\* returns a staircase of small cells; straight-line shortcuts that keep the same clearance turn it into a few smooth segments. The drone follows them with a "pure pursuit" method (aim at a point 0.3 m ahead on the path) at 0.5 m/s, slowing before turns and turning to face its direction of travel.
* *Replanning.* If a newly mapped wall crosses the planned path, the path is dropped and a new one planned.
* *Stuck detection.* A goal is given up if the fence holds the drone still for 4 s, or if the distance still to fly along the path does not shrink for 12 s.
* *Skipping.* A frontier that is still unknown after the drone has been there is skipped, so the drone does not circle forever.
* *Completion.* Exploring ends when all 225 boxes are mapped, when no unmapped box can be reached, or after 25 minutes.

### 3.4 The main topics (mailboxes)

| Topic | Carries |
|---|---|
| `/scan` | Filtered laser scans |
| `/map` | The SLAM map (5 cm cells) |
| `/odom` | The drone's position and speed |
| `/cmd_vel` | "Fly this way" commands from the explorer |
| `/saranyu/mission_state` | IDLE, EXPLORE, RETURN_HOME, LANDING, DONE or ABORTED |
| `/saranyu/mission_status` | Everything the planner is doing, for the monitor |
| `/saranyu/path_raw`, `/saranyu/path` | The A* path cell by cell, and the smoothed path being flown |
| `/saranyu/fence_state` | clear, slowing or stop |

---

## 4. The commands and what each one does

### 4.1 What happens when you type `simdrone`

1. **Checks ROS 2 Jazzy** is installed and loads it. Any other ROS workspace your terminal has loaded (for example `~/ros2_ws`) is ignored, so this folder always runs exactly its own copy.
2. **Builds** the simulation package into `build/` and `install/` inside this folder, but only on the first run or after a file in `src/` has changed (it first checks that every required package is installed and prints the `apt install` command if not).
3. **Opens the mission monitor** in a second terminal window.
4. **Starts the launch file**, which:
   1. stops any Gazebo left running by an earlier run (problem 5),
   2. starts Gazebo with the arena,
   3. loads the drone model and places it on the launch pad,
   4. starts the bridge, the scan filter, the map layers and SLAM Toolbox,
   5. after 3 s starts the flight interface (the drone takes off),
   6. after 4 s starts the explorer, which begins the mission as soon as the drone is airborne,
   7. opens RViz.
5. **When you press Ctrl+C**, it shuts everything down, including Gazebo and the monitor window.

### 4.2 All commands

| Command | What it does |
|---|---|
| `bash install_simdrone.sh && source ~/.bashrc` | One-time setup: adds `simdrone`, checks packages, builds |
| `simdrone` | Runs the standard mission (Section 4.1) |
| `simdrone path_algo:=NAME` | Same, with the path planner `algorithms/NAME.py` |
| `simdrone explore_algo:=NAME` | Same, with the exploration algorithm `algorithms/NAME.py` |
| `simdrone SETTING:=VALUE ...` | Same, with any setting from Section 4.3 |
| `simdrone --save-map NAME` | Run in a second terminal during a mission: saves the live map to `maps/NAME.png` and `maps/NAME.yaml` |
| `simdrone --monitor` | Opens only the mission monitor |
| `simdrone --check` | Checks that all required packages are installed |
| `simdrone --rebuild` | Forces a rebuild, then runs |
| `simdrone --help` | Shows this list |

While a mission runs, it can be controlled from another terminal (first run `source /opt/ros/jazzy/setup.bash` there):

| Command | Effect |
|---|---|
| `ros2 topic pub --once /saranyu/return_home std_msgs/msg/Empty "{}"` | Stop exploring and fly home now |
| `ros2 topic pub --once /saranyu/mission_abort std_msgs/msg/Empty "{}"` | Stop and hover in place |
| `ros2 topic echo /saranyu/mission_state` | Print the mission state |

### 4.3 Settings

| Setting | Default | Meaning |
|---|---|---|
| `explore_algo`, `path_algo`, `map_algo` | `frontier_explorer`, `astar`, `map_processor` | Algorithm files in `algorithms/` (without `.py`) |
| `world` | `arena` | `arena`, `maze` (another maze), or the path of a world file |
| `target_altitude` | `1.0` | Flying height (m) |
| `max_speed` | `1.0` | Speed limit (m/s) |
| `robot_radius`, `fence_distance`, `fence` | `0.30`, `0.5`, `true` | Drone size and virtual fence |
| `lidar_range` | `6.0` | Laser range (m) |
| `scan_matching` | `false` | SLAM Toolbox scan matching (problem 3) |
| `floor_filter` | `true` | Remove floor hits from the scans (problem 3) |
| `kill_stale` | `true` | Stop leftover Gazebo before starting (problem 5) |
| `gui`, `rviz` | `true` | Set `false` to run without the Gazebo window or RViz |

### 4.4 Reading the mission monitor

The monitor shows the two algorithms at work, twice a second. A typical screen:

```
SARANYU MISSION MONITOR   state: EXPLORE   t = 89.5 s   pose from: tf
Drone (  7.35,   3.55) yaw  175.9 deg   home (7.50, -0.75)   fence: clear   airborne
Map   51/225 arena boxes mapped (22.7 %)   boxes with an object inside: 2
Algorithms from ~/Documents/saranyu_drone_sim/algorithms
   exploration: frontier_explorer.py (FrontierExplorer.find_frontiers)   path: astar.py (AStarPlanner.plan)
1) FRONTIER EXPLORATION  - decides WHERE to go next
   frontier clusters: 0   reachable candidates: 0   skipped (visited, still unknown): 0
   nearest frontier: -   current goal: (8.53, 4.53)  [box I5]
2) PATH PLANNER (A*)  - decides HOW to get there (shortest safe path)
   last plan -> box I5: OK   grid start (227, 129) -> goal (210, 145)   (through unmapped space)
   A* path 104 cells = 5.44 m  ->  smoothed to 7 waypoints, 5.33 m flown   (5.3 ms)
   clearance kept from walls: full (0.36 m)   path still to fly: 3.31 m
3) PROGRESS   goals reached 15   skipped 1   replans 4   stuck 0   A* calls 23   flown 37.1 m
Arena (north up)   D drone  T goal  H home   . mapped  # object in box  ? unknown
      A B C D E F G H I J K L M N O
  ...
   7  ? ? ? ? ? ? ? # . ? ? ? ? ? ?
   6  ? ? ? ? ? ? . . . . ? ? ? ? .
   5  ? ? ? ? ? ? ? ? T . . . . ? .
   4  ? ? ? ? ? ? . D . . . . . # .
   3  ? ? ? ? ? . . . . . . . . . .
   2  ? ? ? ? ? . . . . . . . . . .
   1  ? ? ? ? ? . . . . . . . . . .
  pad               H                 <- launch area outside the entry
Recent events
    76.0s  Frontier -> (8.68, 6.43) A* 2.2 m | 3 frontiers | 50/225 boxes
    79.0s  Frontier -> (7.53, 3.78) A* 4.2 m | 1 frontiers | 51/225 boxes
    84.7s  Newly mapped wall crosses the path: replanning
```

This screen (from a test run, 89.5 s into the mission) shows a moment with no frontier in view: the drone is heading for the nearest unmapped box, I5, through space it has not seen yet, and will switch back to a frontier as soon as one appears.

### 4.5 Testing your own algorithms

The mission runs whatever is in `algorithms/`. To test a new algorithm, copy its `.py` file there and name it when starting, for example `simdrone path_algo:=dstar_lite`. No rebuild is needed. The file must provide:

| Type | Method (in a class, or as a plain function) | Returns |
|---|---|---|
| Exploration | `find_frontiers(free_mask, unknown_mask, inflated_mask=None)` | `(frontier_mask, clusters)`; each cluster a dictionary with `"cells": [(x, y), ...]` |
| Path planning | `plan(obstacle_mask, start, goal)` | A list of `(x, y)` grid cells from start to goal, or `None` |
| Map reading | A class with `update(msg)`, `free_mask`, `occupied_mask`, `unknown_mask`, `world_to_grid()`, `grid_to_world()` | |

Masks are 2D NumPy arrays of True/False indexed `[y, x]`; `obstacle_mask` is True where the drone may not fly. An exploration class may also define `select_frontier(clusters, robot_cell)` to choose the cluster itself; otherwise the nearest reachable one is used. If a file is missing, a built-in version is used and the log says so; if an algorithm crashes, the error is printed and the mission carries on.

---

## 5. Problems we faced and how we solved them

The simulation did not work first time. These are the problems in the order we met them, what we saw, why it happened and what we changed. Problems 2 to 5 were found by comparing Gazebo (the truth) with RViz (the drone's belief) and by reading the ROS 2 log files in `~/.ros/log`.

| # | Problem | Cause | Fix |
|---|---|---|---|
| 1 | Laser rays drawn from the arena corner in Gazebo | Gazebo's display panel could not find the sensor | Display only; data verified correct in RViz |
| 2 | Mission ended at once, drone never entered the maze | Completion rule, doorway too narrow in the map, drone on the map's very edge | New completion rule, second A* try, enlarged planning grid |
| 3 | RViz showed walls that do not exist; drone drawn in the wrong place | Map drift from scan matching, laser hitting the floor, two coordinate frames mixed | Scan matching off, floor filter, gentler acceleration, one frame for everything |
| 4 | Drone stopped in the middle of exploring | The explorer program crashed on its first warning message | Logging corrected; tests now catch this |
| 5 | Gazebo window without the drone; data from two simulations mixed | Gazebo left running after Ctrl+C; window started separately | Old Gazebo stopped automatically; one Gazebo process |
| 6 | Zig-zag paths, false "stuck" alarms, paths around unseen wall ends | Smaller bugs in the explorer | Corrected and re-tested |

### Problem 1: the laser rays started from the corner of the arena

**What we saw.** In Gazebo's *Visualize Lidar* panel the blue laser rays did not start at the drone but at the south-west corner of the arena, while the drone sat on its launch pad several metres away.

<p align="center">
  <img src="images/p1a_lidar_rays_from_corner.jpg" width="49%" alt="Rays start at the arena corner">
  <img src="images/p1c_lidar_corner_again.jpg" width="49%" alt="Rays at the corner again">
</p>

**Why.** The panel finds the sensor through its topic name and then draws the rays at the sensor's position. The Gazebo log showed `The lidar entity with topic '/scan' could not be found`. When the panel cannot find the sensor, it draws the scan at the world's zero point, which is the arena's corner. The data itself was correct: RViz, which places the scan using the drone's real position, drew the walls around the drone, and the shape of the rays matched what the drone could see from the pad.

<p align="center"><img src="images/p1b_lidar_corner_vs_rviz.jpg" width="80%" alt="Gazebo draws the rays at the corner, RViz shows the drone at the pad"></p>

**Solution.** Confirmed that only Gazebo's drawing is wrong and the scans are right. (An attempt to fix the panel by opening the Gazebo window later caused problem 5 and was reverted.) **Use the LaserScan display in RViz** to see the laser. This display issue remains; it does not affect the mission.

### Problem 2: the mission ended immediately and the drone never entered the maze

**What we saw.** Three successive versions of the same symptom in the explorer's log:

```
[DONE] mission complete in 0.1 min, flown 0.0 m
[RETURN_HOME] no reachable unmapped area left (0/225 boxes mapped ...)
Cannot plan to box H1: drone outside the current map
```

**Why, and the solution for each.**

1. **Completion rule.** At the launch pad nothing *inside* the arena is mapped yet, so there was no frontier inside the arena and the explorer concluded it was finished. *Fix:* the mission now only ends when all 225 boxes are mapped, and when no frontier is visible the drone flies towards the nearest unmapped box, which leads it through the entrance.
2. **The entrance looked too narrow.** The entrance is 0.95 m wide. Keeping 0.36 m from both sides leaves 0.23 m, only four map cells. SLAM draws thin walls one or two cells thicker than they are, which closed the gap completely, so A\* found no way in. *Fix:* if A\* finds no path, it tries again keeping only the drone's own 0.30 m radius clear; the virtual fence keeps the drone centred in the doorway.
3. **The drone was on the edge of the map.** SLAM Toolbox makes its map just large enough to hold what the laser has hit. At the pad every wall is north of the drone and nothing to the south is in range, so the drone sat exactly on the map's southern edge, and a few millimetres of hovering drift put it *outside* the map, where no path can start. *Fix:* the explorer enlarges its planning grid with unknown cells so that it always covers the whole arena, the launch pad and the drone with a 2 m margin.

### Problem 3: RViz showed walls that do not exist, and the drone in the wrong place

**What we saw.** In Gazebo the corridor was clear, but in RViz the laser showed walls there; the drone pushed against nothing with its fence on "stop"; RViz drew the drone inside a closed box (G2) it could never have entered; and the small cost-map window that should be centred on the drone was 2.9 m away from it.

<p align="center">
  <img src="images/p3a_gazebo_true_maze.jpg" width="49%" alt="Gazebo: the true maze">
  <img src="images/p3b_rviz_costmap_offset.jpg" width="49%" alt="RViz: the window around the drone is 2.9 m away from the drone">
</p>
<p align="center">
  <img src="images/p3c_rviz_fence_stop.jpg" width="49%" alt="RViz: fence stopping the drone">
  <img src="images/p3d_rviz_drone_in_wrong_box.jpg" width="49%" alt="RViz: drone drawn inside a closed box">
</p>
<p align="center"><img src="images/p3e_recording_1330.jpg" width="80%" alt="Screen recording: Gazebo shows the drone at the entrance while RViz draws it elsewhere"><br><em>Frames from the screen recording: Gazebo shows the drone at the entrance, RViz draws it more than 1 m away.</em></p>

**Why.** Three separate causes added together.

1. **The map slid away from the real world.** In the simulation the drone's position comes straight from Gazebo and is exact. SLAM Toolbox still tried to "correct" it by matching each new scan against the map (*scan matching*). In a maze of long, identical 1 m corridors, a scan fits equally well a metre further along the corridor, so the correction slid the whole map by metres. Walls then appeared where Gazebo had none.
2. **The laser hit the floor.** The scanner is fixed to the drone and only sees a flat plane. A drone tilts to speed up and to brake; at 11 degrees of tilt, beams from 1.1 m above the floor reach the floor about 5.5 m away, inside the 6 m range. Those floor hits look exactly like wall points, and SLAM drew them as straight "phantom walls" across open corridors.
3. **Two frames were mixed.** The map is in the `map` frame, but the explorer and the map layers took the drone's position from the `odom` frame. Once the map had slid, the explorer believed the drone was in one place while planning on a map drawn somewhere else, and flew into walls.

**Solution.**

1. **Scan matching switched off in the simulation** (`scan_matching:=false`). The map is built from the exact position, so it lines up with Gazebo. (The real drone's position estimate does drift, so on the real drone scan matching stays on.)
2. **A floor filter** (`scan_filter.py`). For every laser beam it calculates, from the drone's current tilt and height, where that beam would meet the floor; a return at that distance is a floor hit and is removed. The drone's **maximum acceleration was also halved** to 1 m/s², which keeps it within about 6 degrees of level. In a test at 11.5 degrees of tilt the filter removed all 26 floor hits in a scan and kept every real wall point.
3. **One frame for everything.** Every part that plans or draws on the map now asks TF for the drone's position *in the map frame* (`saranyu_pose.py`).

### Problem 4: the drone stopped in the middle of exploring

**What we saw.** After about a minute the drone stopped at box I1 and hovered there; its goal marker stayed one metre away and nothing changed for over a minute.

<p align="center">
  <img src="images/p4_drone_stopped.jpg" width="49%" alt="Drone hovering at I1">
  <img src="images/p4b_recording_1428.jpg" width="49%" alt="Recording frames: the drone does not move for 80 s">
</p>

**Why.** The ROS 2 launch log showed `explorer.py: process has died (exit code 1)` in every run, a few seconds after a goal had been chosen. The explorer wrote ordinary messages and warnings through one line of code, and ROS 2 does not allow one line to log at two different levels; it raised an error, `Logger severity cannot be changed between calls`, at the first warning (for example "goal unreachable"). The explorer program stopped, the drone received no more commands, and the flight interface held it in a hover. RViz kept showing the last goal marker, so it looked as if the planner had frozen.

**Solution.** Warnings and ordinary messages now use separate lines of code (the same fix was applied to another tool with the same pattern). The offline test used to check the explorer now enforces the same ROS 2 rule, so this kind of error is caught before it reaches the simulation. In addition, an error inside a plugged-in algorithm is now printed and the mission continues.

### Problem 5: Gazebo did not show the drone, and two simulations ran at once

**What we saw.** The Gazebo window did not show the drone, while RViz was still receiving data. The log also showed messages such as `TF_OLD_DATA ignoring data from the past ... at time 215.18` only a few seconds after a fresh start.

**Why.**

1. **Gazebo left running.** Pressing Ctrl+C does not always stop Gazebo (in one run it had to be killed by force). A leftover Gazebo keeps simulating its own drone and keeps sending its position, clock and laser scans into ROS 2. The new run then received data from two drones mixed together: positions jumped, the clock jumped back and forth (215 s and 5 s), and the map and mission went wrong.
2. **The window started separately.** To work around problem 1 the Gazebo window had been started as a separate program, without the version setting the simulation uses, so it could show a different (empty) simulation.

**Solution.** The launch file now stops any leftover Gazebo before starting (`kill_stale:=true`), `simdrone` stops Gazebo again when you press Ctrl+C, and the Gazebo server and window run together as one program again.

### Problem 6: smaller bugs found while testing

* **Zig-zag flying.** Path shortcuts were tested against a stricter safety map than A\* used, so almost none were accepted and the drone flew A\*'s staircase. Now they use the same safety map: a 480-cell path home became 31 straight segments, and the mission became shorter (13.6 instead of 15.3 minutes in the test).
* **False "stuck" alarms.** Progress was measured as straight-line distance to the goal, which in a maze often grows before it shrinks. Now it is measured along the path still to fly.
* **Paths around unseen wall ends.** Unknown cells next to a partly seen wall were not treated as blocked, so A\* could route around the end of the visible part of a wall (once through a real wall). All unknown cells are now blocked.
* **Goal positions after the map grew.** When the map grows, its cell numbering shifts; goals are now stored in metres and converted again when needed.

---

## 6. Results

* **In Gazebo:** the complete mission ran successfully on 13 December 2026: exploration of the whole maze, return to the pad and landing. The map at the top of this page was saved during that run.
* **Offline tests** of the mission code (the true arena geometry, a simulated 6 m laser, a map built the same way as SLAM Toolbox builds it, the real virtual-fence code, and a drone model with a 0.3 s delay and 1 m/s² acceleration limit). The two generated arenas were run with the version just before the `algorithms/` folder was added; the planning logic is the same:

| Arena | Boxes mapped | Mission time | Distance flown | Distance from home after landing | Closest approach to a wall |
|---|---|---|---|---|---|
| Competition-style arena (this world), team algorithms | 225 / 225 | 12.3 min | 310 m | 0.10 m | 0.38 m |
| Randomly generated arena, seed 3 | 225 / 225 | 21.7 min | 550 m | 0.10 m | 0.38 m |
| Randomly generated arena, seed 11 | 225 / 225 | 14.2 min | 355 m | 0.10 m | 0.38 m |

<p align="center"><img src="images/r2_offline_test_flight_path.png" width="520" alt="Flight path in the offline test"><br><em>Flight path in the offline test of the arena: blue at the start of the mission, orange at the end. The drone never came closer than 0.38 m (centre to wall).</em></p>

---

## 7. Folder structure

```
saranyu_drone_sim/
├── simdrone                    the command (Section 4)
├── install_simdrone.sh         one-time setup
├── README.md                   setup, run and troubleshooting
├── docs/PROJECT_GUIDE.md       this guide
├── tools/sim_doctor.sh         diagnostic report for troubleshooting
├── algorithms/                 the algorithms the mission runs
│   ├── frontier_explorer.py    exploration (where to go)
│   ├── astar.py                A* path planning (how to get there, and home)
│   └── map_processor.py        reads the SLAM map
├── maps/                       saved maps (first_simulation _with_path_plan)
├── docs/images/                pictures used in this guide
└── src/saranyu_maze_sim/       the simulation package
    ├── launch/                 starts everything
    ├── worlds/                 the arena (and a second maze)
    ├── urdf/                   the drone model
    ├── scripts/                the programs (nodes) of Section 3.3
    ├── config/                 SLAM and bridge settings
    ├── rviz/                   the RViz screen layout
    └── maps/, models/, docs/   ground-truth maps and world assets
```

`build/` and `install/` are created by the first run and are not part of the repository (see `.gitignore`); they can be deleted at any time.

---

## 8. Known limitations and next steps

**Limitations**

* The drone's position in the simulation comes directly from Gazebo and is exact; the real drone estimates it from the laser (RF2O) and must use scan matching.
* The flight model is a velocity controller, not the real flight-controller firmware (ArduPilot); its gains are estimates and the battery's mass is not yet included.
* Survivors are simple shapes; a realistic human model is needed to test the camera's person detection.
* 1 m corridors leave the 426 mm drone only a few centimetres at doorway corners; the fence slows it there.
* Gazebo's *Visualize Lidar* panel may draw the rays from the arena corner (problem 1); RViz shows them correctly.

**Next steps**

* More worlds: more random competition-style arenas, other mazes and building layouts.
* Survivor detection with the camera (Raspberry Pi AI Camera, IMX500) in the simulation.
* Laser-based position estimation (RF2O) in the simulation, as on the real drone.
* Moving the same mission onto the real drone (Pixhawk 6C, Raspberry Pi 5, RPLIDAR A1M8).

---

*Team Saranyu, MVGR College of Engineering. NIDAR 2026 AirMouse.*
