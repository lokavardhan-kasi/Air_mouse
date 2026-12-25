"""
Dijkstra on the cost map: A* with a zero heuristic. Same path cost as astar.py,
but explores many more cells, which makes a good comparison in results.csv.
"""

import heapq

NAME = 'Dijkstra (8-connected, cost-aware)'
MODE = 'goal'


def plan(problem):
    w = float(problem.params.get('cost_weight', 3.0))
    start, goal = problem.start, problem.goal
    dist = {start: 0.0}
    parent = {start: None}
    heap = [(0.0, start)]
    done = set()
    while heap:
        d, cur = heapq.heappop(heap)
        if cur in done:
            continue
        done.add(cur)
        if cur == goal:
            break
        for nx, ny, step in problem.neighbors8(*cur):
            nd = d + step * (1.0 + w * problem.cell_cost(nx, ny) / 252.0)
            if nd < dist.get((nx, ny), float('inf')):
                dist[(nx, ny)] = nd
                parent[(nx, ny)] = cur
                heapq.heappush(heap, (nd, (nx, ny)))
    problem.stats['expanded'] = len(done)
    if goal not in parent:
        return []
    path, c = [], goal
    while c is not None:
        path.append(c)
        c = parent[c]
    return path[::-1]
