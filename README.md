# Saranyu Drone Simulation (`simdrone`)

**Autonomous indoor exploration drone in Gazebo, for the NIDAR 2026 AirMouse challenge**
Team Saranyu, MVGR College of Engineering

A virtual copy of our drone, *Saranyu V7*, takes off outside a 15 m x 15 m maze and flies in on its own. It explores every grid box while mapping with its LiDAR (SLAM), flies the A\* shortest path back to the launch pad, and lands. One command starts everything:

```bash
simdrone
```

<p align="center">
  <img src="docs/images/r1_slam_map_first_run.png" width="480" alt="Map drawn by the drone in the first successful run">
  <br><em>The map the drone drew by itself in the first successful run (13 December 2026).</em>
</p>

This README covers **setting the simulation up on a new computer**, **running it**, **pushing it to GitHub** and **fixing problems**. How the simulation works, the problems we solved and the test results are in the [project guide](docs/PROJECT_GUIDE.md).

---

## Contents

1. [What is in this repository](#1-what-is-in-this-repository)
2. [Install ROS 2 Jazzy and Gazebo Harmonic (new computer)](#2-install-ros-2-jazzy-and-gazebo-harmonic-new-computer)
3. [Get the repository](#3-get-the-repository)
4. [One-time setup](#4-one-time-setup)
5. [Run the simulation](#5-run-the-simulation)
6. [Check that everything works](#6-check-that-everything-works)
7. [Updating](#7-updating)
8. [Pushing this folder to GitHub (terminal or website)](#8-pushing-this-folder-to-github)
9. [Troubleshooting and debug commands](#9-troubleshooting-and-debug-commands)

---

## 1. What is in this repository

Everything `simdrone` uses is in this one folder. It does **not** need `~/ros2_ws`, `saranyu_v7_description` or any other package of ours.

```
saranyu_drone_sim/
├── simdrone                       the command: builds if needed, starts Gazebo, SLAM, RViz and the mission
├── install_simdrone.sh            one-time setup: adds `simdrone` to ~/.bashrc, checks packages, builds
├── README.md                      this file
├── algorithms/                    the team algorithms the mission runs (edit or add files here)
│   ├── frontier_explorer.py       exploration: WHERE to go next
│   ├── astar.py                   A* path planning: HOW to get there, and home
│   └── map_processor.py           reads the SLAM map
├── maps/                          saved maps (simdrone --save-map NAME)
├── tools/sim_doctor.sh            diagnostic report for troubleshooting (section 9)
├── docs/
│   ├── PROJECT_GUIDE.md           how it works, problems solved, results
│   └── images/                    pictures for the guide
└── src/saranyu_maze_sim/          the ROS 2 package (built into build/ and install/)
    ├── launch/maze_sim.launch.py      starts everything (simdrone calls this)
    ├── launch/navigation2.launch.py   optional: Nav2 on a saved map
    ├── worlds/arena_15x15.sdf         Gazebo world: NIDAR-style 15 x 15 m arena (default)
    ├── worlds/small_maze.sdf          Gazebo world: 24 x 28 m maze (world:=maze)
    ├── models/small_maze/             Gazebo model + texture used by small_maze.sdf
    ├── urdf/saranyu_v7_gazebo.urdf    Saranyu V7 airframe (links, masses, rotors)
    ├── urdf/saranyu_v7_sim.urdf.xacro drone for Gazebo: motors, flight controller, LiDAR, IMU, odometry
    ├── config/bridge.yaml             ROS 2 <-> Gazebo topic bridge
    ├── config/slam_toolbox_sim.yaml   SLAM Toolbox settings
    ├── config/nav2_params.yaml        optional Nav2 settings
    ├── rviz/                          RViz layouts
    ├── maps/                          ground-truth maps of both worlds (+ survivor positions)
    ├── scripts/                       the ROS 2 nodes (explorer, flight interface, map layers, ...)
    └── algorithms/                    example algorithms for the planner tester
```

`build/`, `install/` and `log/` are created on each computer by the first run and are kept out of Git by `.gitignore`.

**Computer needed:** Ubuntu **24.04** (64-bit), 8 GB RAM or more, a GPU with working drivers recommended (Gazebo's LiDAR uses the GPU). A virtual machine works but is slow; see section 9.

---

## 2. Install ROS 2 Jazzy and Gazebo Harmonic (new computer)

Skip this section if `ls /opt/ros/jazzy` already shows files. These are the official ROS 2 Jazzy steps for Ubuntu 24.04; run them one block at a time.

**2.1 Language settings (UTF-8)**
```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

**2.2 Add the ROS 2 software source**
```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

**2.3 Install ROS 2 Jazzy (desktop) and the build tools**
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools git
```

**2.4 Install Gazebo Harmonic and the packages the simulation uses**

`ros-jazzy-ros-gz` installs Gazebo Harmonic together with the ROS 2 bridge.
```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-lifecycle-manager ros-jazzy-tf2-ros-py \
  python3-colcon-common-extensions python3-numpy python3-pil mesa-utils
```
Optional, only for the Nav2 launch (`navigation2.launch.py`):
```bash
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

**2.5 Quick test**
```bash
source /opt/ros/jazzy/setup.bash
ros2 --help | head -3          # prints "usage: ros2 ..."
gz sim --versions              # prints 8.x.x (Gazebo Harmonic)
```

There is no need to add `source /opt/ros/jazzy/setup.bash` to `~/.bashrc` for the simulation: `simdrone` loads ROS 2 by itself.

---

## 3. Get the repository

```bash
mkdir -p ~/Documents
git clone https://github.com/Monish1902/saranyu_drone_sim.git ~/Documents/saranyu_drone_sim
cd ~/Documents/saranyu_drone_sim
```

The folder can live anywhere (`simdrone` finds its own files), but `~/Documents/saranyu_drone_sim` matches the defaults in the launch file. If the repository is private, Git asks for a username and a **personal access token** (not the GitHub password); see section 9.

No Git? Download the ZIP from the GitHub page (**Code → Download ZIP**) and unzip it: `unzip saranyu_drone_sim-main.zip -d ~/Documents && mv ~/Documents/saranyu_drone_sim-main ~/Documents/saranyu_drone_sim`

---

## 4. One-time setup

```bash
cd ~/Documents/saranyu_drone_sim
bash install_simdrone.sh && source ~/.bashrc
```

This:
1. adds one line to `~/.bashrc` (ending in `# saranyu-simdrone`) that defines the `simdrone` command;
2. checks that every package from section 2.4 is installed (if one is missing it prints the exact `sudo apt install ...` command and stops);
3. builds the simulation package into `build/` and `install/` in this folder (about 30 s).

To undo: delete the line ending in `# saranyu-simdrone` from `~/.bashrc`.

---

## 5. Run the simulation

```bash
simdrone
```

What you should see:
1. The terminal prints `[simdrone] World: arena (15 x 15 m) ...`.
2. Three windows open: **Gazebo** (the virtual world), **RViz** (the drone's map and plan) and the **mission monitor** (a terminal showing what the planner is doing).
3. After about 5 s the drone takes off from the orange launch pad, flies through the entry (box H1) and starts exploring. RViz shows the map growing.
4. When all 225 grid boxes are mapped, it flies the A\* shortest path home and lands. The monitor shows `DONE` (about 12 to 15 minutes).

Stop at any time with **Ctrl+C** in the terminal where you typed `simdrone`; it closes Gazebo and the monitor as well.

### All commands

| Command | What it does |
|---|---|
| `simdrone` | Standard mission in the arena |
| `simdrone world:=maze` | Same in the 24 x 28 m maze |
| `simdrone path_algo:=NAME` | Use `algorithms/NAME.py` as the path planner (`explore_algo:=`, `map_algo:=` likewise) |
| `simdrone gui:=false` | No Gazebo window (much lighter; RViz still shows everything) |
| `simdrone SETTING:=VALUE` | Any setting: `target_altitude`, `max_speed`, `lidar_range`, `fence`, `rviz`, ... (list in the [guide, section 4.3](docs/PROJECT_GUIDE.md#43-settings)) |
| `simdrone --save-map NAME` | In a second terminal during a run: saves the live map to `maps/NAME.png` + `.yaml` |
| `simdrone --monitor` | Opens only the mission monitor |
| `simdrone --check` | Checks that all required packages are installed |
| `simdrone --rebuild` | Rebuilds the package, then runs |
| `simdrone --help` | Shows the command list |

Mission control from another terminal (first run `source /opt/ros/jazzy/setup.bash` there):

| Command | Effect |
|---|---|
| `ros2 topic echo /saranyu/mission_state` | Prints the mission state (EXPLORE, RETURN_HOME, LANDING, DONE) |
| `ros2 topic pub --once /saranyu/return_home std_msgs/msg/Empty "{}"` | Stop exploring and fly home now |
| `ros2 topic pub --once /saranyu/mission_abort std_msgs/msg/Empty "{}"` | Stop and hover in place |
| `ros2 topic pub --once /saranyu/mission_start std_msgs/msg/Empty "{}"` | Start the mission (only needed if it was launched with `autostart:=false`) |

**Testing your own algorithm:** copy the `.py` file into `algorithms/` and run, for example, `simdrone path_algo:=my_planner`. No rebuild is needed. The functions it must provide are listed in the [guide, section 4.5](docs/PROJECT_GUIDE.md#45-testing-your-own-algorithms).

---

## 6. Check that everything works

Run the doctor; it changes nothing and saves a report in your home folder:

```bash
bash ~/Documents/saranyu_drone_sim/tools/sim_doctor.sh           # computer + installation
bash ~/Documents/saranyu_drone_sim/tools/sim_doctor.sh --live    # while simdrone is running
```

Every line should be `[ OK ]` or `[INFO]`. For a `[FAIL]` line, see section 9.

Manual checks while `simdrone` runs (in a second terminal):

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/saranyu_drone_sim/install/setup.bash
ros2 topic hz /scan                      # LiDAR: about 8 Hz
ros2 topic hz /odom                      # drone position: about 50 Hz
ros2 topic echo --once /saranyu/airborne # data: true once the drone has taken off
ros2 run tf2_ros tf2_echo map base_link  # drone position in the map
gz topic -l | grep -E "scan|saranyu"     # Gazebo side of the bridge
```

---

## 7. Updating

On the other computer, after changes have been pushed to GitHub:

```bash
cd ~/Documents/saranyu_drone_sim
git pull
simdrone            # rebuilds by itself when files in src/ changed
```

If `git pull` complains about local changes: `git stash`, then `git pull` (your changes are kept in the stash; `git stash pop` brings them back).

---

## 8. Pushing this folder to GitHub

Done once, on the computer that has the working simulation (`~/Documents/saranyu_drone_sim`).

**8.1 Create an empty repository on GitHub.** On <https://github.com/new>: name `saranyu_drone_sim`, choose Public or Private, and do **not** tick "Add a README", ".gitignore" or "license" (this folder already has them). Click **Create repository**.

**8.2 First push**
```bash
cd ~/Documents/saranyu_drone_sim
git config --global user.name  "Monish"                      # once per computer
git config --global user.email "monishsalapu@gmail.com"      # once per computer
git init -b main
git add .
git status                       # check: no build/, install/ or log/ listed
git commit -m "Saranyu drone simulation (simdrone): arena, drone model, SLAM, frontier + A* mission"
git remote add origin https://github.com/Monish1902/saranyu_drone_sim.git
git push -u origin main
```
When Git asks for a password, paste a **personal access token**: GitHub → Settings → Developer settings → Personal access tokens → *Tokens (classic)* → Generate, with the `repo` scope. (Or install the GitHub CLI, `sudo apt install gh`, and run `gh auth login` once.)

**8.3 Later changes**
```bash
cd ~/Documents/saranyu_drone_sim
git add . && git commit -m "describe the change" && git push
```

**8.4 Give your friend access** (private repository only): GitHub repository page → Settings → Collaborators → Add people.

**8.5 Upload through the GitHub website (no terminal, no token)**

Use this if `git push` fails with an authentication error.
1. Unzip `saranyu_drone_sim.zip` (right-click → *Extract Here*). You get a folder `saranyu_drone_sim`.
2. Create the empty repository as in 8.1.
3. On the new repository's page click **uploading an existing file** (or **Add file → Upload files**).
4. Open the extracted `saranyu_drone_sim` folder in the file manager, press **Ctrl+A** to select everything inside it, and drag it onto the GitHub page. (Press **Ctrl+H** first to show the hidden files `.gitignore` and `.gitattributes`, so they are uploaded too.) Drag the *contents* of the folder, not the folder itself, so `README.md` ends up at the top of the repository.
5. Wait until the list of files stops growing (68 files), write a message such as "Saranyu drone simulation" and click **Commit changes**.
6. Check on GitHub that you see `simdrone`, `install_simdrone.sh`, `README.md`, `algorithms/`, `src/`, `docs/`, `maps/` and `tools/` at the top level.

**8.6 Setting it up on your friend's laptop from the ZIP**

Either download it from GitHub (repository page → **Code → Download ZIP**, saved as `~/Downloads/saranyu_drone_sim-main.zip`) or copy `saranyu_drone_sim.zip` to their `Downloads` folder with a USB stick. Then, after section 2 (ROS 2 + Gazebo) is installed, paste in a terminal:

```bash
cd ~/Downloads
# zip from GitHub ("Download ZIP"):
unzip -o saranyu_drone_sim-main.zip -d ~/Documents && mv ~/Documents/saranyu_drone_sim-main ~/Documents/saranyu_drone_sim
# OR the zip copied directly:
# unzip -o saranyu_drone_sim.zip -d ~/Documents

cd ~/Documents/saranyu_drone_sim
bash install_simdrone.sh && source ~/.bashrc
simdrone
```

In the file manager the folder is then at **Home → Documents → saranyu_drone_sim**. If `~/Documents/saranyu_drone_sim` already exists from an earlier copy, delete or rename it first (`mv ~/Documents/saranyu_drone_sim ~/Documents/saranyu_drone_sim_old`).

---

## 9. Troubleshooting and debug commands

**Start here:** run `bash tools/sim_doctor.sh` (and `--live` while the simulation runs). It checks Ubuntu, ROS 2, Gazebo, every package, the repository files, the `simdrone` command, the drone model and the last launch log, and saves a report you can send for help.

**Full reset** (fixes most "it worked before" problems):
```bash
pkill -f "gz sim"; pkill -f rviz2; pkill -f mission_monitor
ros2 daemon stop
cd ~/Documents/saranyu_drone_sim && rm -rf build install log
simdrone                     # rebuilds from scratch
```

### Installation and setup

| Problem | Cause | Fix |
|---|---|---|
| `simdrone: command not found` | `~/.bashrc` not reloaded, or setup not run | `source ~/.bashrc`; if still missing: `cd ~/Documents/saranyu_drone_sim && bash install_simdrone.sh && source ~/.bashrc` |
| `simdrone` starts an old copy / another folder | the alias still points to the old folder | run `bash install_simdrone.sh` again from the folder you want; check with `grep saranyu-simdrone ~/.bashrc` |
| `ROS 2 Jazzy not found (/opt/ros/jazzy/setup.bash)` | ROS 2 not installed, or wrong Ubuntu version | `lsb_release -a` must say 24.04; then section 2 |
| `Missing: ros_gz_sim slam_toolbox ...` | packages not installed | copy the `sudo apt install ...` line it prints, or section 2.4 |
| `E: Unable to locate package ros-jazzy-...` | ROS 2 software source not added | section 2.2, then `sudo apt update` |
| `Build failed` | broken build folders, or missing colcon | `rm -rf build install log && simdrone --rebuild`; `sudo apt install python3-colcon-common-extensions` |
| `git clone` asks for a password and fails | GitHub no longer accepts passwords | use a personal access token (section 8.2) or `gh auth login` |
| `bash: ./simdrone: Permission denied` | the file lost its executable flag | use `bash simdrone`, or `chmod +x simdrone install_simdrone.sh tools/sim_doctor.sh` |

### Gazebo and graphics

| Problem | Cause | Fix |
|---|---|---|
| Gazebo window black, crashes, or shows `ogre2` / `OpenGL 3.3` errors | missing or old GPU driver, or a virtual machine | install the GPU driver (`sudo ubuntu-drivers install`, reboot); in a VM run `LIBGL_ALWAYS_SOFTWARE=1 simdrone` |
| Gazebo window does not open on Wayland, or `Could not load the Qt platform plugin` | Qt with Wayland | `QT_QPA_PLATFORM=xcb simdrone` (or log in with "Ubuntu on Xorg") |
| Laptop with NVIDIA + Intel graphics: very slow | Gazebo runs on the Intel GPU | `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia simdrone`, or choose "NVIDIA (Performance mode)" in `nvidia-settings` |
| Very slow (real-time factor far below 100 % at the bottom right of Gazebo) | weak CPU/GPU | `simdrone gui:=false` (no Gazebo window; RViz shows the mission) |
| No drone in Gazebo, positions jump, `TF_OLD_DATA` messages | a Gazebo from an earlier run is still running | `pkill -f "gz sim"`, then `simdrone` (it also kills leftovers itself, `kill_stale:=true`) |
| *Visualize Lidar* rays start at the arena corner | Gazebo GUI panel only | ignore: RViz shows the real scan; or close and reopen the panel, choose `/scan` and press refresh |

### Mission, LiDAR and map

| Problem | Check | Fix |
|---|---|---|
| Drone stays on the pad | `ros2 topic echo --once /saranyu/airborne`; `gz topic -l \| grep saranyu` | Gazebo must be running and not paused (press ▶ at the bottom left); restart with the full reset above |
| No LiDAR data / empty map | `ros2 topic hz /scan` and `gz topic -e -t /scan -n 1` | if Gazebo has no scan either, it is the GPU (see Graphics); if only ROS lacks it: `pkill -f "gz sim"` and restart |
| RViz: `Fixed Frame [map] does not exist` | `ros2 topic hz /map` | wait 5 to 10 s for SLAM's first map; if it never comes, check `/scan` above |
| Mission state never leaves `IDLE` | `ros2 topic echo /saranyu/mission_state` | it starts once the drone is airborne; start it by hand: `ros2 topic pub --once /saranyu/mission_start std_msgs/msg/Empty "{}"` |
| Mission ends at once with `DONE ... flown 0.0 m` | read the monitor's "Recent events" | an old version: `git pull`; then run again |
| Drone hovers and stops exploring | monitor window, and `grep -i "died\|error" ~/.ros/log/latest/launch.log` | if a node died, the log shows which one and why; send the doctor report |
| Log says `path_algo "NAME": ... not found. Using the package team A*.` (or `... Using the built-in frontier detection.` / `... Using the package copy.`) | the name after `path_algo:=` (or `explore_algo:=`, `map_algo:=`) has no `.py` file in `algorithms/` | check `ls algorithms/` and give the name without `.py` |
| Another ROS 2 computer on the same Wi-Fi interferes (strange extra topics) | `ros2 topic list` shows topics that are not ours | `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` before `simdrone`, or use a different `export ROS_DOMAIN_ID=42` |

### Logs and more debug commands

```bash
# ROS 2 logs of the last run
less ~/.ros/log/latest/launch.log
grep -Ei "error|exception|died|traceback" ~/.ros/log/latest/launch.log | tail -30

# run with all output saved to a file
simdrone 2>&1 | tee ~/simdrone_run.log

# what is running (second terminal, after sourcing as in section 6)
ros2 node list
ros2 topic list
ros2 topic echo /saranyu/fence_state            # clear / slowing / stop
ros2 run tf2_tools view_frames                  # writes frames.pdf with the TF tree

# Gazebo side
gz sim --versions
gz topic -l
gz topic -e -t /scan -n 1 | head -30

# check the drone model builds (after the first simdrone run)
source /opt/ros/jazzy/setup.bash && source ~/Documents/saranyu_drone_sim/install/setup.bash
xacro src/saranyu_maze_sim/urdf/saranyu_v7_sim.urdf.xacro > /tmp/saranyu.urdf && check_urdf /tmp/saranyu.urdf
# (check_urdf comes from: sudo apt install liburdfdom-tools)
```

If you still need help, send the report file printed by `tools/sim_doctor.sh` together with `~/.ros/log/latest/launch.log`.

---

*Team Saranyu, MVGR College of Engineering. NIDAR 2026 AirMouse.*
