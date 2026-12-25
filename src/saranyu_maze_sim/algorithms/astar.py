"""
A* on the cost map (8-connected, cost-aware). Example algorithm for planner_harness.

Step cost = step_length * (1 + cost_weight * cell_cost / 252), so the path keeps to
the middle of corridors (low cost) instead of hugging walls inside the fence band.

Tunable via:  ros2 param set /planner_harness algo_params '{"cost_weight": 5.0}'
"""

import heapq
import math

NAME = 'A* (8-connected, cost-aware)'
MODE = 'goal'


def plan(problem):
    w = float(problem.params.get('cost_weight', 3.0))
    start, goal = problem.start, problem.goal
    gx_goal, gy_goal = goal

    def h(x, y):                                  # octile distance (admissible)
        dx, dy = abs(x - gx_goal), abs(y - gy_goal)
        return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)

    g = {start: 0.0}
    parent = {start: None}
    open_heap = [(h(*start), 0.0, start)]
    closed = set()
    expanded = 0
    while open_heap:
        _, gc, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        expanded += 1
        if cur == goal:
            break
        for nx, ny, step in problem.neighbors8(*cur):
            nxt = (nx, ny)
            if nxt in closed:
                continue
            ng = gc + step * (1.0 + w * problem.cell_cost(nx, ny) / 252.0)
            if ng < g.get(nxt, float('inf')):
                g[nxt] = ng
                parent[nxt] = cur
                heapq.heappush(open_heap, (ng + h(nx, ny), ng, nxt))

    problem.stats['expanded'] = expanded
    if goal not in parent:
        return []
    path, c = [], goal
    while c is not None:
        path.append(c)
        c = parent[c]
    return path[::-1]
