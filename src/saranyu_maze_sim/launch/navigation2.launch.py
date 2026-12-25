"""
Nav2 for Saranyu V7 on a saved map (same idea as turtlebot3_navigation2).

Start the simulator first WITHOUT its own map / map->odom (Nav2's AMCL provides them):
  ros2 launch saranyu_maze_sim maze_sim.launch.py map_source:=nav2 rviz:=false

Then:
  ros2 launch saranyu_maze_sim navigation2.launch.py use_sim_time:=True \
      map:=/home/monish/maps/saranyu_map1.yaml

Starts nav2_bringup (map_server + AMCL + planner/controller/behaviours/BT navigator)
with config/nav2_params.yaml, and RViz with rviz/nav2_saranyu.rviz (the standard
Nav2 layout with a 1 m grid fitted to the 24 x 28 m maze).
The start pose is preset to the arena launch area (7.5, -0.75). Use
"2D Pose Estimate" if the drone is elsewhere (e.g. (2, 2) in world:=maze), then
"Nav2 Goal" to send it somewhere. Close any keyboard teleop first: it also
publishes /cmd_vel.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('saranyu_maze_sim')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='True',
                              description='Use Gazebo /clock'),
        DeclareLaunchArgument('map',
                              default_value=os.path.expanduser('~/maps/saranyu_map1.yaml'),
                              description='Full path to the saved map .yaml'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='Nav2 parameters for Saranyu'),
        DeclareLaunchArgument('autostart', default_value='True',
                              description='Bring Nav2 up automatically'),
        DeclareLaunchArgument('rviz', default_value='True', description='Start RViz2'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(pkg, 'rviz', 'nav2_saranyu.rviz'),
                              description='RViz2 config file'),
    ]

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': autostart,
            'slam': 'False',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config,
                   '--ros-args', '--log-level', 'warn'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(args + [nav2, rviz])
