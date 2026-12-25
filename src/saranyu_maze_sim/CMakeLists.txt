cmake_minimum_required(VERSION 3.8)
project(saranyu_maze_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  worlds
  models
  urdf
  config
  maps
  rviz
  algorithms
  DESTINATION share/${PROJECT_NAME}
)

# ROS nodes (ros2 run saranyu_maze_sim <name>.py)
install(PROGRAMS
  scripts/explorer.py            # mission: frontier exploration + team A*
  scripts/mission_monitor.py     # terminal view of the planner (2nd terminal)
  scripts/flight_interface.py    # take-off, altitude hold, virtual fence
  scripts/scan_filter.py         # /scan_raw -> /scan, floor hits removed
  scripts/map_layers.py          # cost map, local cost map, arena grid
  scripts/wasd_teleop.py         # keyboard flying
  scripts/planner_harness.py     # plug-in algorithm tester
  scripts/map_processor_node.py  # MapProcessor test viewer
  scripts/waypoint_demo.py       # fixed route (maze world)
  scripts/generate_arena.py      # new random arenas
  DESTINATION lib/${PROJECT_NAME}
)

# Plain Python modules imported by the nodes above (installed next to them)
install(FILES
  scripts/team_astar.py          # team A* (unchanged)
  scripts/map_processor.py       # team MapProcessor (unchanged)
  scripts/saranyu_explore.py     # frontiers, obstacle mask, path smoothing
  scripts/saranyu_layers.py      # cost map + arena grid
  scripts/saranyu_pose.py        # drone pose in the map frame (TF)
  scripts/algo_loader.py         # loads your algorithm files from algo_dir
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
