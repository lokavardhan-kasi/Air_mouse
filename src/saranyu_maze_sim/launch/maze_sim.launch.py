"""
Saranyu V7 Gazebo simulation: autonomous maze exploration with frontier exploration +
the team's A*. ROS 2 Jazzy + Gazebo Harmonic. Everything lives in this one package.

  ros2 launch saranyu_maze_sim maze_sim.launch.py autostart:=true    # mission starts once airborne
  ros2 run saranyu_maze_sim mission_monitor.py                       # 2nd terminal: planner view

Algorithms are loaded from ONE folder of your own files (algo_dir, default
~/Documents/saranyu_drone_sim/algorithms): explore_algo:=frontier_explorer  path_algo:=astar
map_algo:=map_processor  (file names without .py). Add a file there and pass its name.

Worlds (world:=):
  arena   15 x 15 m NIDAR AirMouse-style arena, 1 m grid, rooms + 6 survivors (default)
  maze    24 x 28 m small-scale maze from engcang/gazebo_maps
  <path>  any arena made by generate_arena.py (e.g. ~/saranyu_arenas/arena_seed3.sdf)

Starts:
  0. Stops any Gazebo left running by an earlier launch (kill_stale:=true). A leftover
     server keeps publishing its own drone, clock and LiDAR into ROS and corrupts RViz,
     SLAM and the mission (positions and time jump between two simulations).
  1. Gazebo (server + window in one process)
  2. robot_state_publisher with the Saranyu URDF (+ sim sensors/plugins)
  3. Spawns Saranyu at the world's launch point (override with x:= y:= yaw:=)
  4. ros_gz_bridge + scan_filter (/scan_raw -> /scan, frame "laser", floor hits removed)
  5. saranyu_flight_interface: take-off, altitude hold, virtual fence, /cmd_vel -> Gazebo
  6. map_layers: /saranyu/costmap, /saranyu/local_costmap, /saranyu/arena_grid (+ labels)
  7. Map source (map_source:=):
       slam  SLAM Toolbox builds /map live from /scan while the drone explores (default)
       gt    ground-truth map of the chosen world on /map
       none  no /map, only TF map -> odom
       nav2  nothing: Nav2 (navigation2.launch.py) provides /map and map -> odom
  8. explorer (frontier exploration + team A*), idle until mission_start (or autostart)
  9. RViz2

scan_matching:=false (default) builds the SLAM map from Gazebo's exact odometry, so /map
lines up with the Gazebo world. scan_matching:=true turns SLAM Toolbox's scan matching and
loop closing back on (as on the real drone, whose odometry drifts).
"""

import os
import re
import subprocess
import tempfile
import time

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def resolve_world(pkg, world_arg):
    """Return (sdf path, gz world name, ground-truth map yaml, default spawn (x, y, yaw))."""
    if world_arg == 'maze':
        return (os.path.join(pkg, 'worlds', 'small_maze.sdf'), 'small_maze',
                os.path.join(pkg, 'maps', 'small_maze.yaml'), (2.0, 2.0, 0.0))
    if world_arg == 'arena':
        sdf = os.path.join(pkg, 'worlds', 'arena_15x15.sdf')
        gt = os.path.join(pkg, 'maps', 'arena_15x15.yaml')
    else:
        sdf = os.path.abspath(os.path.expanduser(world_arg))
        if not os.path.exists(sdf):
            raise RuntimeError(f'world file not found: {sdf}')
        gt = os.path.splitext(sdf)[0] + '.yaml'
    text = open(sdf).read()
    name = re.search(r'<world\s+name="([^"]+)"', text)
    spawn = re.search(r'Spawn \(launch area\): x=([-\d.]+) y=([-\d.]+) yaw=([-\d.]+)', text)
    return (sdf, name.group(1) if name else 'default', gt,
            tuple(float(v) for v in spawn.groups()) if spawn else (0.0, 0.0, 0.0))


def stop_stale_gazebo():
    """Stop Gazebo processes left over from an earlier launch (Ctrl+C does not always end them)."""
    def running():
        r = subprocess.run(['pgrep', '-f', 'gz sim'], capture_output=True, text=True)
        return [p for p in r.stdout.split() if p.strip() and int(p) != os.getpid()]
    pids = running()
    if not pids:
        return
    print(f'[maze_sim] stopping {len(pids)} Gazebo process(es) left from an earlier run: {" ".join(pids)}')
    subprocess.run(['pkill', '-INT', '-f', 'gz sim'])
    for _ in range(30):
        if not running():
            return
        time.sleep(0.1)
    subprocess.run(['pkill', '-KILL', '-f', 'gz sim'])
    time.sleep(0.5)


def launch_setup(context, *args, **kwargs):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    if lc('kill_stale').lower() == 'true':
        stop_stale_gazebo()

    pkg = get_package_share_directory('saranyu_maze_sim')

    world, world_name, map_yaml, spawn = resolve_world(pkg, lc('world'))
    x = lc('x') or str(spawn[0])
    y = lc('y') or str(spawn[1])
    yaw = lc('yaw') or str(spawn[2])

    xacro_file = os.path.join(pkg, 'urdf', 'saranyu_v7_sim.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'rviz', 'maze_sim.rviz')

    # bridge config: the joint_state topic contains the world name
    bridge_text = open(os.path.join(pkg, 'config', 'bridge.yaml')).read()
    bridge_text = bridge_text.replace('/world/small_maze/', f'/world/{world_name}/')
    bridge_cfg = os.path.join(tempfile.gettempdir(), f'saranyu_bridge_{world_name}.yaml')
    with open(bridge_cfg, 'w') as f:
        f.write(bridge_text)

    robot_description = xacro.process_file(
        xacro_file,
        mappings={'description_file': lc('description_file'),
                  'lidar_z': lc('lidar_z'),
                  'lidar_range': lc('lidar_range')},
    ).toxml()

    # Gazebo server and window in ONE process, started by ros_gz_sim (which also passes
    # --force-version 8, so the window is always the same Gazebo version as the server).
    gz_args = f'-r {world}' + ('' if lc('gui').lower() == 'true' else ' -s')
    map_source = lc('map_source').lower()
    sim_time = {'use_sim_time': True}
    radius = float(lc('robot_radius'))
    fence = float(lc('fence_distance'))

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, **sim_time}]),

        Node(package='ros_gz_sim', executable='create', name='spawn_saranyu', output='screen',
             arguments=['-world', world_name, '-topic', 'robot_description', '-name', 'saranyu',
                        '-x', x, '-y', y, '-z', lc('z'), '-Y', yaw]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
             output='screen', parameters=[{'config_file': bridge_cfg, **sim_time}]),

        Node(package='saranyu_maze_sim', executable='scan_filter.py', name='scan_filter',
             output='screen', parameters=[{'frame_id': 'laser', 'lidar_z': float(lc('lidar_z')),
                                           'enabled': lc('floor_filter').lower() == 'true',
                                           **sim_time}]),

        Node(package='saranyu_maze_sim', executable='map_layers.py', name='map_layers',
             output='screen',
             parameters=[{'robot_radius': radius, 'fence_distance': fence, **sim_time}]),

        TimerAction(period=3.0, actions=[
            Node(package='saranyu_maze_sim', executable='flight_interface.py',
                 name='saranyu_flight_interface', output='screen',
                 parameters=[{
                     'target_altitude': float(lc('target_altitude')),
                     'cmd_timeout': float(lc('cmd_timeout')),
                     'max_vxy': float(lc('max_speed')),
                     'fence_enabled': lc('fence').lower() == 'true',
                     'robot_radius': radius,
                     'fence_distance': fence,
                     **sim_time,
                 }]),
        ]),
    ]

    if lc('explorer').lower() == 'true':
        actions.append(TimerAction(period=4.0, actions=[
            Node(package='saranyu_maze_sim', executable='explorer.py', name='saranyu_explorer',
                 output='screen',
                 parameters=[{'robot_radius': radius, 'fence_distance': fence,
                              'autostart': lc('autostart').lower() == 'true',
                              'algo_dir': lc('algo_dir'), 'explore_algo': lc('explore_algo'),
                              'path_algo': lc('path_algo'), 'map_algo': lc('map_algo'),
                              **sim_time}]),
        ]))

    if map_source == 'slam':
        slam_text = open(os.path.join(pkg, 'config', 'slam_toolbox_sim.yaml')).read()
        slam_text = slam_text.replace('max_laser_range: 6.0', f"max_laser_range: {float(lc('lidar_range'))}")
        slam_text = slam_text.replace('scan_buffer_maximum_scan_distance: 6.0',
                                      f"scan_buffer_maximum_scan_distance: {float(lc('lidar_range'))}")
        if lc('scan_matching').lower() == 'true':
            slam_text = slam_text.replace('use_scan_matching: false', 'use_scan_matching: true')
            slam_text = slam_text.replace('do_loop_closing: false', 'do_loop_closing: true')
        slam_cfg = os.path.join(tempfile.gettempdir(), 'saranyu_slam_toolbox.yaml')
        with open(slam_cfg, 'w') as f:
            f.write(slam_text)
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': slam_cfg, 'use_sim_time': 'true'}.items(),
        ))
    elif map_source in ('gt', 'none'):
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            name='map_to_odom', parameters=[sim_time],
                            arguments=['--frame-id', 'map', '--child-frame-id', 'odom']))

    if map_source == 'gt':
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen', parameters=[{'yaml_filename': map_yaml, **sim_time}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_map', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['map_server'], **sim_time}]),
        ]

    if lc('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', rviz_cfg, '--ros-args', '--log-level', 'warn'],
                            parameters=[sim_time]))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('world', default_value='arena',
                              description='arena | maze | path to a generated arena .sdf'),
        DeclareLaunchArgument('x', default_value='', description='Spawn x [m] (default: world launch point)'),
        DeclareLaunchArgument('y', default_value='', description='Spawn y [m]'),
        DeclareLaunchArgument('z', default_value='0.12', description='Spawn z [m]'),
        DeclareLaunchArgument('yaw', default_value='', description='Spawn yaw [rad]'),
        DeclareLaunchArgument('target_altitude', default_value='1.0',
                              description='Auto take-off / hold altitude [m]'),
        DeclareLaunchArgument('map_source', default_value='slam',
                              description='slam (live mapping) | gt (prebuilt) | none | nav2'),
        DeclareLaunchArgument('robot_radius', default_value='0.30',
                              description='Drone radius incl. props [m] (426 mm frame -> 0.30)'),
        DeclareLaunchArgument('fence_distance', default_value='0.5',
                              description='Virtual fence beyond the drone radius [m]'),
        DeclareLaunchArgument('fence', default_value='true',
                              description='Enforce the virtual fence (slow/stop)'),
        DeclareLaunchArgument('explorer', default_value='true',
                              description='Start the autonomous explorer (idle until mission_start)'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Start the mission automatically once airborne'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.75',
                              description='Hover if /cmd_vel is silent this long [s]'),
        DeclareLaunchArgument('max_speed', default_value='1.0',
                              description='Horizontal speed limit [m/s]'),
        DeclareLaunchArgument('description_file', default_value='saranyu_v7_gazebo.urdf',
                              description='Airframe URDF in saranyu_maze_sim/urdf'),
        DeclareLaunchArgument('lidar_range', default_value='6.0',
                              description='LiDAR maximum range [m]'),
        DeclareLaunchArgument('floor_filter', default_value='true',
                              description='Remove LiDAR beams that hit the floor when the drone tilts'),
        DeclareLaunchArgument('scan_matching', default_value='false',
                              description='SLAM Toolbox scan matching + loop closing (false: map from '
                                          'exact Gazebo odometry, lines up with the world)'),
        DeclareLaunchArgument('lidar_z', default_value='0.10',
                              description='LiDAR height above base_link [m]'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('kill_stale', default_value='true',
                              description='Stop Gazebo processes left running by an earlier launch'),
        DeclareLaunchArgument('algo_dir', default_value=os.path.expanduser('~/Documents/saranyu_drone_sim/algorithms'),
                              description='Folder with your algorithm files'),
        DeclareLaunchArgument('explore_algo', default_value='frontier_explorer',
                              description='Exploration algorithm file in algo_dir (WHERE to go)'),
        DeclareLaunchArgument('path_algo', default_value='astar',
                              description='Path planner file in algo_dir (HOW to get there, and home)'),
        DeclareLaunchArgument('map_algo', default_value='map_processor',
                              description='Map processor file in algo_dir'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
