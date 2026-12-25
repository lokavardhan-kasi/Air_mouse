"""
TEMPLATE: copy this file, rename it (e.g. my_rrt.py) and fill in plan().
Then:  ros2 param set /planner_harness algorithm my_rrt
and click "2D Goal Pose" in RViz. Saving the file reloads it automatically.

No ROS imports are needed. Everything comes in through `problem`:

  problem.costmap        numpy uint8 [height, width], indexed costmap[gy, gx]
                         254 wall, 253 inscribed (drone would touch), 252..1 fence band,
                         0 free, 255 unknown (not mapped yet)
  problem.map            your MapProcessor (free_mask, occupied_mask, unknown_mask,
                         world_to_grid(x, y), grid_to_world(gx, gy), resolution ...)
  problem.start          (gx, gy) drone cell          problem.start_xy  (x, y) metres
  problem.goal           (gx, gy) goal cell or None   problem.goal_xy   (x, y) or None
  problem.resolution     metres per cell (0.05)
  problem.allow_unknown  True if unknown cells may be crossed (exploration)
  problem.arena_grid     int8 [15, 15]: 100 occupied box, 0 free, -1 unknown (row = y)
  problem.params         dict from: ros2 param set /planner_harness algo_params '{"k": 1}'
  problem.stats          dict you fill (e.g. expanded nodes); goes into results.csv

  problem.is_traversable(gx, gy) -> bool       (not wall/inscribed; unknown per allow_unknown)
  problem.cell_cost(gx, gy)      -> 0..252
  problem.neighbors8(gx, gy)     -> (nx, ny, step_len) for traversable neighbours
  problem.grid_to_world(gx, gy) / problem.world_to_grid(x, y)

Return a list of (gx, gy) cells from start to goal, or [] if no path.
For coverage/exploration planners set MODE = "coverage": goal is None and the run
is started with:  ros2 topic pub --once /saranyu/run std_msgs/msg/Empty "{}"
"""

NAME = 'Template (straight line, for illustration only)'
MODE = 'goal'


def plan(problem):
    # Straight line from start to goal; stops before the first blocked cell.
    (x0, y0), (x1, y1) = problem.start, problem.goal
    n = max(abs(x1 - x0), abs(y1 - y0), 1)
    path = []
    for k in range(n + 1):
        c = (round(x0 + (x1 - x0) * k / n), round(y0 + (y1 - y0) * k / n))
        if not problem.is_traversable(*c):
            break
        path.append(c)
    return path
