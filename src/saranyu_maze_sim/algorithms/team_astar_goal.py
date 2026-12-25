"""
Team A* (team_astar.AStarPlanner, unchanged) as a planner_harness algorithm.

The harness builds the obstacle mask the same way explorer.py does: walls, the
drone radius and fence cells with cost >= block_cost are blocked; unknown cells
are blocked unless problem.allow_unknown is True.

  ros2 param set /planner_harness algorithm team_astar_goal
  ros2 param set /planner_harness algo_params '{"block_cost": 128}'
"""

from team_astar import AStarPlanner      # installed next to planner_harness.py
from saranyu_explore import nearest_free

NAME = 'Team A* (AStarPlanner)'
MODE = 'goal'

_planner = AStarPlanner(allow_diagonal=True)


def plan(problem):
    block_cost = int(problem.params.get('block_cost', 128))
    cost = problem.costmap
    blocked = (cost >= block_cost) & (cost != 255)
    if not problem.allow_unknown:
        blocked |= cost == 255
    # start/goal may sit in a cell this stricter mask blocks: move them to the nearest free one
    r = int(0.6 / problem.resolution)
    start = nearest_free(blocked, problem.start, r)
    goal = nearest_free(blocked, problem.goal, r)
    if start is None or goal is None:
        return []
    path = _planner.plan(blocked, start, goal)
    return path or []
