#!/usr/bin/env bash
# =============================================================================
#  sim_doctor.sh - diagnostic report for the Saranyu drone simulation (simdrone)
#
#  Run it when something does not work:
#      bash tools/sim_doctor.sh            # checks the computer and the installation
#      bash tools/sim_doctor.sh --live     # also checks a running simulation
#                                          # (start `simdrone` first, in another terminal)
#
#  It changes nothing. It prints a report and saves it as ~/simdrone_doctor_<date>.txt,
#  which can be sent to whoever is helping you.
# =============================================================================

SIM_HOME="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
REPORT="$HOME/simdrone_doctor_$(date +%Y-%m-%d_%H-%M-%S).txt"
LIVE=false
[ "${1:-}" = "--live" ] && LIVE=true

OK="[ OK ]"; BAD="[FAIL]"; WARN="[WARN]"; INFO="[INFO]"
FAILS=0

exec > >(tee "$REPORT") 2>&1

section() { printf '\n===== %s =====\n' "$*"; }
ok()   { printf '%s %s\n' "$OK" "$*"; }
bad()  { printf '%s %s\n' "$BAD" "$*"; FAILS=$((FAILS + 1)); }
warn() { printf '%s %s\n' "$WARN" "$*"; }
info() { printf '%s %s\n' "$INFO" "$*"; }

echo "Saranyu simdrone diagnostic report - $(date)"
echo "Repository folder: $SIM_HOME"

# --------------------------------------------------------------------- system
section "Computer"
if [ -r /etc/os-release ]; then
  . /etc/os-release
  if [ "${VERSION_ID:-}" = "24.04" ]; then ok "Ubuntu $VERSION_ID ($PRETTY_NAME)"
  else bad "Needs Ubuntu 24.04 for ROS 2 Jazzy; this is: ${PRETTY_NAME:-unknown}"; fi
fi
info "Kernel: $(uname -r)   CPU cores: $(nproc)   RAM: $(free -h | awk '/Mem:/ {print $2}')"
info "Desktop session: ${XDG_SESSION_TYPE:-unknown}  (wayland can need QT_QPA_PLATFORM=xcb, see README)"
avail=$(df -BG --output=avail "$SIM_HOME" 2>/dev/null | tail -1 | tr -dc '0-9')
if [ -n "$avail" ] && [ "$avail" -lt 3 ]; then warn "Only ${avail} GB free disk space"; else info "Free disk space: ${avail:-?} GB"; fi
if systemd-detect-virt -q 2>/dev/null; then
  warn "Running in a virtual machine ($(systemd-detect-virt)): Gazebo's GPU LiDAR may need LIBGL_ALWAYS_SOFTWARE=1 (see README)"
fi

section "Graphics (Gazebo needs OpenGL 3.3+)"
command -v lspci >/dev/null 2>&1 && lspci | grep -Ei 'vga|3d|display' | sed "s/^/$INFO GPU: /"
if command -v glxinfo >/dev/null 2>&1; then
  renderer=$(glxinfo -B 2>/dev/null | grep -E "OpenGL renderer string" | cut -d: -f2-)
  version=$(glxinfo -B 2>/dev/null | grep -E "OpenGL core profile version string" | cut -d: -f2-)
  info "OpenGL renderer:${renderer:- (none)}"
  info "OpenGL core version:${version:- (none)}"
  echo "$renderer" | grep -qi "llvmpipe\|software" && warn "Software rendering (llvmpipe): Gazebo will be slow; install the GPU driver if there is one"
else
  info "glxinfo not installed (optional): sudo apt install mesa-utils"
fi
command -v nvidia-smi >/dev/null 2>&1 && info "NVIDIA driver: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>/dev/null)"

# --------------------------------------------------------------------- ROS 2
section "ROS 2 Jazzy"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  bad "ROS 2 Jazzy is not installed (/opt/ros/jazzy missing): follow README section 2"
else
  # same clean environment as simdrone: only ROS 2 Jazzy + this repository
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH \
        GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH IGN_GAZEBO_RESOURCE_PATH
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  ok "ROS 2 $ROS_DISTRO found ($(command -v ros2))"
  info "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (default)}   ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-default}"
  for p in ros_gz_sim ros_gz_bridge slam_toolbox xacro robot_state_publisher rviz2 \
           nav2_map_server nav2_lifecycle_manager tf2_ros tf2_ros_py; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then ok "package $p"; else bad "package $p missing"; fi
  done
  ros2 pkg prefix nav2_bringup >/dev/null 2>&1 && ok "package nav2_bringup (optional, Nav2 only)" \
    || info "package nav2_bringup not installed (optional, only for the Nav2 launch)"
fi
command -v colcon >/dev/null 2>&1 && ok "colcon" || bad "colcon missing: sudo apt install python3-colcon-common-extensions"
python3 -c "import numpy" >/dev/null 2>&1 && ok "python3-numpy $(python3 -c 'import numpy; print(numpy.__version__)')" \
  || bad "python3-numpy missing: sudo apt install python3-numpy"
python3 -c "import PIL" >/dev/null 2>&1 && ok "python3-pil (only for generate_arena.py previews)" \
  || info "python3-pil not installed (optional: sudo apt install python3-pil)"

section "Gazebo Harmonic"
if command -v gz >/dev/null 2>&1; then
  v=$(gz sim --versions 2>/dev/null | head -1)
  if echo "$v" | grep -q "^8\."; then ok "gz sim $v (Harmonic)"
  else warn "gz sim version '$v' (expected 8.x = Harmonic)"; fi
else
  bad "gz command not found: sudo apt install ros-jazzy-ros-gz"
fi
pgrep -fa "gz sim" | grep -v pgrep | sed "s/^/$INFO running: /"

# --------------------------------------------------------------------- repository
section "Repository files"
for f in simdrone install_simdrone.sh \
         src/saranyu_maze_sim/package.xml src/saranyu_maze_sim/CMakeLists.txt \
         src/saranyu_maze_sim/launch/maze_sim.launch.py \
         src/saranyu_maze_sim/worlds/arena_15x15.sdf src/saranyu_maze_sim/worlds/small_maze.sdf \
         src/saranyu_maze_sim/models/small_maze/model.sdf \
         src/saranyu_maze_sim/urdf/saranyu_v7_sim.urdf.xacro src/saranyu_maze_sim/urdf/saranyu_v7_gazebo.urdf \
         src/saranyu_maze_sim/config/bridge.yaml src/saranyu_maze_sim/config/slam_toolbox_sim.yaml \
         src/saranyu_maze_sim/rviz/maze_sim.rviz \
         algorithms/frontier_explorer.py algorithms/astar.py algorithms/map_processor.py; do
  [ -f "$SIM_HOME/$f" ] && ok "$f" || bad "$f missing (incomplete clone? run: git status)"
done
if grep -q "# saranyu-simdrone" "$HOME/.bashrc" 2>/dev/null; then
  ok "simdrone command in ~/.bashrc: $(grep '# saranyu-simdrone' "$HOME/.bashrc" | head -1)"
  grep "# saranyu-simdrone" "$HOME/.bashrc" | grep -q "$SIM_HOME/simdrone" \
    || warn "~/.bashrc points simdrone to another folder: run  bash install_simdrone.sh  here again"
else
  bad "simdrone command not set up: cd $SIM_HOME && bash install_simdrone.sh && source ~/.bashrc"
fi
if [ -f "$SIM_HOME/install/.simdrone_built" ]; then ok "package built (install/ present)"
else warn "package not built yet: it is built on the first  simdrone  run (or: simdrone --build)"; fi

if [ -f "$SIM_HOME/install/setup.bash" ] && [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source "$SIM_HOME/install/setup.bash"
  if xacro "$SIM_HOME/src/saranyu_maze_sim/urdf/saranyu_v7_sim.urdf.xacro" > /tmp/simdrone_urdf_check.urdf 2>/tmp/simdrone_xacro_err.txt; then
    ok "drone model (xacro) builds: $(grep -c '<link' /tmp/simdrone_urdf_check.urdf) links"
  else
    bad "drone model (xacro) fails:"; sed 's/^/        /' /tmp/simdrone_xacro_err.txt | head -10
  fi
fi

# --------------------------------------------------------------------- last run
section "Last launch log (~/.ros/log/latest)"
LOG="$HOME/.ros/log/latest/launch.log"
if [ -f "$LOG" ]; then
  info "$LOG ($(date -r "$LOG"))"
  grep -Ei "error|exception|traceback|died|failed|not found" "$LOG" | tail -25 | sed 's/^/        /'
  [ -z "$(grep -Ei 'error|exception|died|failed' "$LOG")" ] && ok "no errors in the last launch log"
else
  info "no launch log yet (simdrone has not been run on this computer)"
fi

# --------------------------------------------------------------------- live checks
if $LIVE; then
  section "Running simulation (--live)"
  if ! pgrep -f "gz sim" >/dev/null 2>&1; then
    bad "Gazebo is not running: start  simdrone  in another terminal first"
  else
    ok "Gazebo is running"
    topics=$(timeout 10 ros2 topic list 2>/dev/null)
    for t in /clock /scan /odom /map /tf /saranyu/airborne /saranyu/mission_state /saranyu/costmap; do
      echo "$topics" | grep -qx "$t" && ok "topic $t exists" || bad "topic $t missing"
    done
    for t in /scan /odom /clock; do
      r=$(timeout 6 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
      [ -n "$r" ] && ok "$t publishing at ${r} Hz" || bad "$t is not publishing"
    done
    s=$(timeout 5 ros2 topic echo --once /saranyu/mission_state 2>/dev/null | grep data | cut -d"'" -f2)
    info "mission state: ${s:-(no message yet)}"
    a=$(timeout 5 ros2 topic echo --once /saranyu/airborne 2>/dev/null | grep data | awk '{print $2}')
    info "airborne: ${a:-(no message)}"
    timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -m1 -A1 "Translation" | sed "s/^/$INFO TF map->base_link: /"
    info "Gazebo topics for the drone:"; timeout 5 gz topic -l 2>/dev/null | grep -E "scan|saranyu" | sed 's/^/        /'
    f=$(timeout 5 gz topic -e -t /scan -n 1 2>/dev/null | grep -m1 -A1 'frame' | tr -s ' \n' ' ')
    info "LiDAR frame in Gazebo: ${f:-(no scan)}"
    n=$(pgrep -fc "gz sim" 2>/dev/null)
    [ "${n:-0}" -gt 2 ] && warn "$n gz sim processes: a leftover simulation may be running (pkill -f 'gz sim')"
  fi
fi

# --------------------------------------------------------------------- summary
section "Summary"
if [ "$FAILS" -eq 0 ]; then ok "No problems found."
else printf '%s %d problem(s) found: see the [FAIL] lines above and README section 9.\n' "$BAD" "$FAILS"; fi
echo "Report saved to: $REPORT"
